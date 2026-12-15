#include <Wire.h>
#include <EEPROM.h>
#include <stddef.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// V4: AUTOCAL tras ARM y estabilizacion; A0/A1/A2 corresponden a ejes 1/2/3.
// Calibracion nominal local 80-100; objetivos PID 85-95.
// V3: feedback mecanico autonomo, calibracion persistente y activacion explicita.
// ARM -> PIDON eje (o PIDON ALL) -> SET eje angulo. HOLD detiene el PID.
// CAL eje entradaADC cuentaA anguloA cuentaB anguloB. SAVE guarda en EEPROM.
// No necesita PING. Al reiniciar nunca se arma automaticamente.
// AXIS panel 5DOF: Uno + PCA9685, seis servos y tres cursores de potenciometro.
// USB 115200. A4=SDA, A5=SCL. A0-A2 solo lectura, sin pull-up.
// VCC del PCA=5V del Uno; V+=fuente externa 5V; GND comun.
// Programar con V+ apagado y el brazo apoyado: al iniciar se apagan salidas.
const byte N=6;
const byte ADC_PIN[3]={A0,A1,A2};
const int INICIAL[N]={90,90,90,90,90,30};
const int MAXIMO[N]={180,180,180,180,180,90};
Adafruit_PWMServoDriver pwm(0x40);
float orden[N]={90,90,90,90,90,30},destino[N]={90,90,90,90,90,30};
float salida[N]={90,90,90,90,90,30};
float velocidad=10,ticksPorUs=0;
bool activo=false,pausado=true,pcaListo=false;
unsigned long ultimoContacto=0,ultimoPaso=0,ultimoADC=0,ultimoEstado=0;
char linea[112];byte usados=0;bool desbordado=false;
uint16_t adc[3]={0,0,0};
struct Cal {bool valida;byte entrada;uint16_t a,b;float qa,qb;};
struct Pid {bool activo;float kp,ki,kd,integral,anterior,derivada;};
Cal cal[3]={};Pid pid[3]={};
float medido[3]={0,0,0};bool sensorValido[3]={false,false,false};
const float CORRECCION_MAX=5.0;
float terms[3][3]={}; bool saturated[3]={};
// Ventana inicial de prueba: confirmar espacio libre alrededor de 90 grados.
const float AUTO_LO=80, AUTO_HI=100;
bool autoRun=false; byte autoAxis=0, autoPhase=0;
unsigned long autoSince=0; uint16_t autoA=0, autoB=0, autoStart=0;
Cal pending[3]={};

float potFiltrado[3]={0,0,0};
struct Config { uint32_t magic; Cal c[3]; float gains[3][3]; uint16_t crc; };
uint16_t checksum(const Config &c){
 const byte *p=(const byte*)&c; uint16_t h=0xFFFF;
 for(unsigned int i=0;i<offsetof(Config,crc);i++){h^=p[i];for(byte j=0;j<8;j++)h=(h&1)?(h>>1)^0xA001:h>>1;}return h;
}
void guardar(){Config c={};c.magic=0x41584934UL;for(byte i=0;i<3;i++){c.c[i]=cal[i];c.gains[i][0]=pid[i].kp;c.gains[i][1]=pid[i].ki;c.gains[i][2]=pid[i].kd;}c.crc=checksum(c);EEPROM.put(0,c);}
void cargar(){Config c;EEPROM.get(0,c);if(c.magic!=0x41584934UL||c.crc!=checksum(c))return;
 for(byte i=0;i<3;i++){Cal &a=c.c[i];if(a.valida&&a.entrada<3&&a.a>=2&&a.a<=1021&&a.b>=2&&a.b<=1021&&abs((int)a.a-(int)a.b)>=20&&isfinite(a.qa)&&isfinite(a.qb)&&a.qa>=0&&a.qa<=180&&a.qb>=0&&a.qb<=180&&fabs(a.qa-a.qb)>=5)cal[i]=a;
 if(isfinite(c.gains[i][0])&&c.gains[i][0]>=0&&c.gains[i][0]<=5&&isfinite(c.gains[i][1])&&c.gains[i][1]>=0&&c.gains[i][1]<=5&&isfinite(c.gains[i][2])&&c.gains[i][2]>=0&&c.gains[i][2]<=1){pid[i].kp=c.gains[i][0];pid[i].ki=c.gains[i][1];pid[i].kd=c.gains[i][2];}}
}
float limitar(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
void leerSensores(){
 for(byte i=0;i<3;i++){
  (void)analogRead(ADC_PIN[i]);uint16_t sum=0;
  for(byte k=0;k<4;k++)sum+=analogRead(ADC_PIN[i]);
  adc[i]=(sum+2)/4;
  if(ultimoADC==0)potFiltrado[i]=adc[i];
  else potFiltrado[i]+=.20f*((float)adc[i]-potFiltrado[i]);
 }
 for(byte i=0;i<3;i++){
  sensorValido[i]=false;
  if(cal[i].valida){
   Cal &c=cal[i];uint16_t raw=adc[c.entrada];
   medido[i]=c.qa+(potFiltrado[c.entrada]-c.a)*(c.qb-c.qa)/((float)c.b-c.a);
   sensorValido[i]=raw>=2&&raw<=1021&&isfinite(medido[i])&&medido[i]>=0&&medido[i]<=180;
  }
 }
 ultimoADC=millis();
}
void retener(){
 autoRun=false;
 // Congelar exactamente el ultimo pulso enviado, incluido el corrector PID.
 for(byte i=0;i<N;i++)orden[i]=destino[i]=salida[i];
 for(byte i=0;i<3;i++){pid[i].activo=false;pid[i].integral=0;pid[i].derivada=0;}
 pausado=true;
}
bool enviar(byte i,float q){
 if(!pcaListo)return false;
 // Mapa 0-180 -> 544-2400 us; pinza limitada a 90, NO remapear a pulso completo.
 float us=544.0+q*(2400.0-544.0)/180.0;
 return pwm.setPWM(i,0,(uint16_t)lround(us*ticksPorUs))==0;
}
void arreglo(const float *v,byte n){for(byte i=0;i<n;i++){if(i)Serial.print(',');Serial.print(v[i],2);}}
void estado(unsigned long id,bool ok,const __FlashStringHelper *mensaje,bool completo){
 Serial.print(F("{\"fw\":\"AXIS_USB_PCA_1\",\"id\":"));Serial.print(id);
 Serial.print(F(",\"ok\":"));Serial.print(ok?F("true"):F("false"));
 Serial.print(F(",\"msg\":\""));Serial.print(mensaje);Serial.print('"');
 Serial.print(F(",\"armed\":"));Serial.print(activo?F("true"):F("false"));
 Serial.print(F(",\"halted\":"));Serial.print(pausado?F("true"):F("false"));
 Serial.print(F(",\"driverReady\":"));Serial.print(pcaListo?F("true"):F("false"));
 Serial.print(F(",\"rt\":"));Serial.print(completo?F("false"):F("true"));
 Serial.print(F(",\"mode\":\""));Serial.print(F("PANEL"));Serial.print('"');
 Serial.print(F(",\"revision\":5,\"autonomous\":true"));
 Serial.print(F(",\"autoCal\":"));Serial.print(autoRun?F("true"):F("false"));
 Serial.print(F(",\"ms\":"));Serial.print(millis());
 Serial.print(F(",\"speed\":"));Serial.print(velocidad,1);
 Serial.print(F(",\"pos\":["));arreglo(orden,N);
 Serial.print(F("],\"target\":["));arreglo(destino,N);
 Serial.print(F("],\"output\":["));arreglo(salida,N);
 Serial.print(F("],\"adc\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');Serial.print(adc[i]);}
 Serial.print(F("],\"actual\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');if(sensorValido[i])Serial.print(medido[i],2);else Serial.print(F("null"));}
 Serial.print(F("],\"enabled\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');Serial.print(pid[i].activo?F("true"):F("false"));}
 Serial.print(F("],\"terms\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');Serial.print('[');for(byte j=0;j<3;j++){if(j)Serial.print(',');if(pid[i].activo)Serial.print(terms[i][j],3);else Serial.print(F("null"));}Serial.print(']');}
 Serial.print(F("],\"sat\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');Serial.print(pid[i].activo&&saturated[i]?F("true"):F("false"));}
 Serial.print(F("],\"adcAgeMs\":"));Serial.print(millis()-ultimoADC);
 if(completo){
  Serial.print(F(",\"min\":[0,0,0,0,0,0],\"max\":[180,180,180,180,180,90]"));
  Serial.print(F(",\"pidFw\":\"AXIS_PID_1\",\"feedbackFw\":\"AXIS_FB_A012_1\",\"cal\":["));
  for(byte i=0;i<3;i++){
   if(i)Serial.print(',');
   Cal &c=cal[i];
   if(!c.valida){Serial.print(F("null"));continue;}
   Serial.print(F("{\"adc\":"));Serial.print(c.entrada);
   Serial.print(F(",\"a\":"));Serial.print(c.a);Serial.print(F(",\"qa\":"));Serial.print(c.qa,2);
   Serial.print(F(",\"b\":"));Serial.print(c.b);Serial.print(F(",\"qb\":"));Serial.print(c.qb,2);Serial.print('}');
  }
  Serial.print(F("],\"gains\":["));for(byte i=0;i<3;i++){if(i)Serial.print(',');Serial.print('[');Serial.print(pid[i].kp,3);Serial.print(',');Serial.print(pid[i].ki,3);Serial.print(',');Serial.print(pid[i].kd,3);Serial.print(']');}Serial.print(']');
 }
 Serial.println('}');ultimoEstado=millis();
}
void fallo(){retener();pcaListo=false;estado(0,false,F("ERROR_I2C_APOYAR_BRAZO"),true);}
bool numero(const char *s,float &v){if(!s)return false;char *end;v=strtod(s,&end);return end!=s&&*end=='\0'&&isfinite(v);}
bool eje(const char *s,byte &i,byte maximo){float v;if(!numero(s,v)||v<1||v>maximo||v!=floor(v))return false;i=(byte)v-1;return true;}
bool enMovimiento(){for(byte i=0;i<N;i++)if(fabs(destino[i]-orden[i])>.15)return true;return false;}
void abortAuto(const __FlashStringHelper *msg){autoRun=false;retener();estado(0,false,msg,true);}
void startAuto(){
 autoRun=true;autoAxis=0;autoPhase=0;autoSince=millis();
 for(byte i=0;i<3;i++){pid[i].activo=false;pending[i]=Cal();}
 autoStart=adc[0];destino[0]=AUTO_LO;
}
void stepAuto(){
 if(!autoRun)return;
 if(!activo||pausado||!pcaListo){autoRun=false;return;}
 byte i=autoAxis; unsigned long now=millis();
 if(adc[i]<3||adc[i]>1020){abortAuto(F("AUTO_SENSOR_INVALIDO"));return;}
 if(now-autoSince>20000UL){abortAuto(F("AUTO_TIMEOUT"));return;}
 static unsigned long stableSince=0; static byte lastAxis=255,lastPhase=255;
 if(enMovimiento()){stableSince=now;return;}
 // Esperar estabilizacion despues de alcanzar la orden.
 if(lastAxis!=i||lastPhase!=autoPhase){stableSince=now;lastAxis=i;lastPhase=autoPhase;}
 if(now-stableSince<1200)return;
 uint16_t raw=(uint16_t)lround(potFiltrado[i]);
 if(autoPhase==0){autoA=raw;destino[i]=AUTO_HI;autoPhase=1;}
 else if(autoPhase==1){autoB=raw;if(abs((int)autoB-(int)autoA)<20){abortAuto(F("AUTO_SIN_RESPUESTA_ADC"));return;}destino[i]=90;autoPhase=2;}
 else {
  float mid=(autoA+autoB)*.5f;
  if(fabs(raw-mid)>fmax(4.0f,abs((int)autoB-(int)autoA)*.15f)||fabs(raw-autoStart)>fmax(5.0f,abs((int)autoB-(int)autoA)*.20f)){abortAuto(F("AUTO_NO_REPETIBLE_O_NO_LINEAL"));return;}
  Cal &c=pending[i];c.valida=true;c.entrada=i;c.a=autoA;c.b=autoB;c.qa=AUTO_LO;c.qb=AUTO_HI;
  if(++autoAxis==3){
   for(byte j=0;j<3;j++)cal[j]=pending[j];
   leerSensores();guardar();autoRun=false;
   for(byte j=0;j<3;j++){pid[j].activo=true;pid[j].integral=0;pid[j].derivada=0;pid[j].anterior=medido[j];}
   estado(0,true,F("AUTO_CAL_OK_PID_ON"),true);return;
  }
  autoPhase=0;autoStart=adc[autoAxis];destino[autoAxis]=AUTO_LO;
 }
 autoSince=now;stableSince=now;
}
void procesar(char *s){
 char *t[10];byte n=0;char *tok=strtok(s," \t");
 while(tok&&n<10){t[n++]=tok;tok=strtok(NULL," \t");}
 if(n<2||tok)return;
 char *end;unsigned long id=strtoul(t[0],&end,10);if(!id||*end)return;
 const char *cmd=t[1];byte axis;float v[6];
 if(!strcmp(cmd,"HELLO")||!strcmp(cmd,"STATUS")||!strcmp(cmd,"PING")){
  if(n!=2){estado(id,false,F("ARGUMENTOS"),true);return;}
  ultimoContacto=millis();estado(id,pcaListo,pcaListo?F("LISTO"):F("PCA_NO_DISPONIBLE"),strcmp(cmd,"PING")!=0);return;
 }
 if(autoRun&&strcmp(cmd,"HOLD")&&strcmp(cmd,"DISARM")){estado(id,false,F("AUTO_EN_CURSO"),true);return;}
 if(!strcmp(cmd,"AUTOCAL")){
  if(n!=2||!activo||pausado||!pcaListo||enMovimiento()){estado(id,false,F("ARM_Y_ESPERAR"),true);return;}
  for(byte i=0;i<3;i++)if(fabs(salida[i]-90)>0.5f||adc[i]<3||adc[i]>1020){estado(id,false,F("AUTO_REQUIERE_90_Y_SENSOR_VALIDO"),true);return;}
  startAuto();estado(id,true,F("AUTO_INICIADO"),true);return;
 }
 if(!strcmp(cmd,"SAVE")){if(n!=2|| (activo&&!pausado)){estado(id,false,F("HOLD_ANTES_DE_SAVE"),true);return;}guardar();estado(id,true,F("EEPROM_GUARDADA"),true);return;}
 if(!strcmp(cmd,"HOLD")){
  if(n!=2){estado(id,false,F("ARGUMENTOS"),true);return;}
  retener();ultimoContacto=millis();estado(id,pcaListo,F("PWM_RETENIDO_PID_OFF"),true);return;
 }
 if(!strcmp(cmd,"DISARM")){if(n!=2){estado(id,false,F("ARGUMENTOS"),true);return;}retener();bool ok=pcaListo;for(byte i=0;i<N;i++)if(pwm.setPWM(i,0,4096)!=0)ok=false;activo=false;if(!ok)pcaListo=false;estado(id,ok,F("SALIDAS_DESACTIVADAS_APOYAR_BRAZO"),true);return;}
 if(!strcmp(cmd,"ARM")){
  if(n!=2||activo||!pcaListo){estado(id,false,F("YA_ACTIVO_O_PCA_NO_DISPONIBLE"),true);return;}
  for(byte i=0;i<3;i++)if(cal[i].valida&&(!sensorValido[i]||INICIAL[i]<fmin(cal[i].qa,cal[i].qb)||INICIAL[i]>fmax(cal[i].qa,cal[i].qb))){estado(id,false,F("REVISAR_SENSOR_Y_RANGO_INICIAL"),true);return;}
  for(byte i=0;i<N;i++){if(!enviar(i,INICIAL[i])){fallo();estado(id,false,F("ERROR_ARM"),true);return;}orden[i]=destino[i]=salida[i]=INICIAL[i];}
  activo=true;pausado=false;ultimoContacto=ultimoPaso=millis();estado(id,true,F("ACTIVADO_EN_INICIAL"),true);return;
 }
 if(!strcmp(cmd,"RESUME")){
  if(n!=2||!activo||!pcaListo){estado(id,false,F("ACTIVAR_PRIMERO"),true);return;}
  pausado=false;ultimoContacto=ultimoPaso=millis();estado(id,true,F("ORDENES_HABILITADAS"),true);return;
 }
 if(!strcmp(cmd,"SPEED")){
  if(n!=3||!numero(t[2],v[0])||v[0]<1||v[0]>30){estado(id,false,F("VELOCIDAD_1_30"),true);return;}
  velocidad=v[0];ultimoContacto=millis();estado(id,true,F("VELOCIDAD"),true);return;
 }
 if(!strcmp(cmd,"SET")){
  if(n!=4||!eje(t[2],axis,6)||!numero(t[3],v[0])||v[0]<0||v[0]>MAXIMO[axis]){estado(id,false,F("DESTINO_NO_VALIDO"),true);return;}
  if(!activo||pausado||!pcaListo){estado(id,false,F("ACTIVAR_O_HABILITAR"),true);return;}
  if(axis<3&&cal[axis].valida){float lo=fmin(cal[axis].qa,cal[axis].qb),hi=fmax(cal[axis].qa,cal[axis].qb);if(v[0]<lo+5||v[0]>hi-5){estado(id,false,F("FUERA_DE_CALIBRACION"),true);return;}}
  destino[axis]=v[0];ultimoContacto=millis();estado(id,true,F("DESTINO_ACEPTADO"),true);return;
 }
 if(!strcmp(cmd,"CAL")){
  if(n!=8||!eje(t[2],axis,3)){estado(id,false,F("FORMATO_CAL"),true);return;}
  for(byte j=0;j<5;j++)if(!numero(t[j+3],v[j])){estado(id,false,F("NUMERO_CAL"),true);return;}
  if(enMovimiento()||pid[0].activo||pid[1].activo||pid[2].activo){estado(id,false,F("DETENER_Y_DESACTIVAR_PID"),true);return;}
  // CAL eje entradaADC cuentaA anguloA cuentaB anguloB
  if(v[0]<0||v[0]>2||v[0]!=floor(v[0])||v[1]<2||v[1]>1021||v[1]!=floor(v[1])||v[3]<2||v[3]>1021||v[3]!=floor(v[3])||fabs(v[3]-v[1])<20||v[2]<0||v[2]>180||v[4]<0||v[4]>180||fabs(v[4]-v[2])<5){estado(id,false,F("CALIBRACION_INVALIDA"),true);return;}
  for(byte i=0;i<3;i++)if(i!=axis&&cal[i].valida&&cal[i].entrada==(byte)v[0]){estado(id,false,F("ADC_REPETIDO"),true);return;}
  cal[axis].valida=true;cal[axis].entrada=(byte)v[0];cal[axis].a=(uint16_t)v[1];cal[axis].qa=v[2];cal[axis].b=(uint16_t)v[3];cal[axis].qb=v[4];
  leerSensores();guardar();ultimoContacto=millis();estado(id,true,F("CALIBRACION_GUARDADA_EEPROM"),true);return;
 }
 if(!strcmp(cmd,"PID")){
  if(n!=6||!eje(t[2],axis,3)||!numero(t[3],v[0])||!numero(t[4],v[1])||!numero(t[5],v[2])||v[0]<0||v[0]>5||v[1]<0||v[1]>5||v[2]<0||v[2]>1){estado(id,false,F("GANANCIAS_INVALIDAS"),true);return;}
  Pid &p=pid[axis];p.kp=v[0];p.ki=v[1];p.kd=v[2];
  // Actualizacion sin salto integral; la salida tambien tiene limite de velocidad.
  p.integral=0; // ensayo limpio; se conserva limite de velocidad de salida
  p.anterior=medido[axis];p.derivada=0;ultimoContacto=millis();estado(id,true,F("GANANCIAS_GUARDADAS"),true);return;
 }
 if(!strcmp(cmd,"PIDRESET")){
  if(n!=3||!eje(t[2],axis,3)||!activo||pausado||enMovimiento()||!pid[axis].activo||!sensorValido[axis]){estado(id,false,F("PIDRESET_REQUIERE_EJE_ACTIVO_ESTABLE"),true);return;}
  pid[axis].integral=0;pid[axis].derivada=0;pid[axis].anterior=medido[axis];for(byte j=0;j<3;j++)terms[axis][j]=0;saturated[axis]=false;estado(id,true,F("PID_RESET_OK"),true);return;
 }
 if(!strcmp(cmd,"PIDOFF")){
  if(n!=3||!eje(t[2],axis,3)){estado(id,false,F("EJE_INVALIDO"),true);return;}
  pid[axis].activo=false;pid[axis].integral=0;orden[axis]=destino[axis]=salida[axis];
  ultimoContacto=millis();estado(id,true,F("PID_OFF_PWM_CONSERVADO"),true);return;
 }
 if(!strcmp(cmd,"PIDON")){
  bool all=n==3&&!strcmp(t[2],"ALL");
  if(n!=3||(!all&&!eje(t[2],axis,3))||!activo||pausado||!pcaListo||enMovimiento()){estado(id,false,F("ARM_Y_DETENER_ANTES_DE_PID"),true);return;}
  for(byte i=0;i<3;i++)if(all||i==axis){
   Cal &c=cal[i];float lo=fmin(c.qa,c.qb),hi=fmax(c.qa,c.qb);
   if(!c.valida||!sensorValido[i]||medido[i]<lo||medido[i]>hi||orden[i]<lo||orden[i]>hi){estado(id,false,F("CALIBRAR_Y_VERIFICAR_RANGO"),true);return;}
  }
  for(byte i=0;i<3;i++)if(all||i==axis){Pid &p=pid[i];p.activo=true;p.anterior=medido[i];p.derivada=0;p.integral=0;}
  ultimoPaso=millis();estado(id,true,F("PID_AUTONOMO_ACTIVADO"),true);return;
 }
 estado(id,false,F("COMANDO_DESCONOCIDO"),true);
}
void setup(){
 Serial.begin(115200);analogReference(DEFAULT);
 for(byte i=0;i<3;i++){pinMode(ADC_PIN[i],INPUT);digitalWrite(ADC_PIN[i],LOW);}
 for(byte i=0;i<3;i++){pid[i].kp=.35;pid[i].ki=.05;pid[i].kd=.01;}
 cargar();leerSensores();Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
 Wire.setWireTimeout(25000,true);
#endif
 pcaListo=pwm.begin();
 if(pcaListo){
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000,true);
#endif
  for(byte i=0;i<16;i++)if(pwm.setPWM(i,0,4096)!=0)pcaListo=false;
  pwm.setPWMFreq(50);ticksPorUs=pwm.getOscillatorFrequency()/((pwm.readPrescale()+1)*1000000.0);
 }
 ultimoContacto=ultimoPaso=millis();estado(0,pcaListo,F("ARRANQUE_SIN_ACTIVAR"),true);
}
void actualizar(unsigned long ahora){
 if(!activo||pausado||!pcaListo||ahora-ultimoPaso<20)return;
 float tiempo=(ahora-ultimoPaso)/1000.0,dt=limitar(tiempo,.001,.2);
 // La rampa no compensa retrasos con saltos grandes; PID usa el tiempo transcurrido.
 float paso=(autoRun?5.0f:velocidad)*fmin(dt,.04);ultimoPaso=ahora;
 // Validar todos los sensores activos antes de modificar cualquier salida.
 for(byte i=0;i<3;i++)if(pid[i].activo){Cal &c=cal[i];if(!sensorValido[i]||medido[i]<fmin(c.qa,c.qb)-3||medido[i]>fmax(c.qa,c.qb)+3){retener();estado(0,false,F("FEEDBACK_FUERA_DE_INTERVALO_PID_OFF"),true);return;}}
 for(byte i=0;i<N;i++){
  float error=destino[i]-orden[i];float ref=fabs(error)<=paso?destino[i]:orden[i]+(error>0?paso:-paso);
  float nueva=ref;
  if(i<3&&pid[i].activo){
   Cal &c=cal[i];Pid &p=pid[i];float lo=fmin(c.qa,c.qb),hi=fmax(c.qa,c.qb);
   if(!sensorValido[i]||medido[i]<lo-3||medido[i]>hi+3){retener();estado(0,false,F("FEEDBACK_FUERA_DE_INTERVALO_PID_OFF"),true);return;}
   float e=ref-medido[i];
   if(fabs(e)<0.5f)e=0; // banda muerta; conserva la compensacion integral
   p.derivada=.75*p.derivada+.25*(medido[i]-p.anterior)/dt;p.anterior=medido[i];
   float candidato=limitar(p.integral+p.ki*e*dt,-CORRECCION_MAX,CORRECCION_MAX);
   float correccion=p.kp*e+candidato-p.kd*p.derivada;
   // Anti-windup: integrar solo si no satura, o si el error descarga la integral.
   if(fabs(correccion)<=CORRECCION_MAX||(correccion>0&&e<0)||(correccion<0&&e>0))p.integral=candidato;
   terms[i][0]=p.kp*e;terms[i][1]=p.integral;terms[i][2]=-p.kd*p.derivada;
   float raw=terms[i][0]+terms[i][1]+terms[i][2];saturated[i]=fabs(raw)>CORRECCION_MAX;
   correccion=limitar(raw,-CORRECCION_MAX,CORRECCION_MAX);
   nueva=limitar(ref+correccion,lo,hi);
   nueva=limitar(nueva,salida[i]-10*fmin(dt,.04),salida[i]+10*fmin(dt,.04));
  }
  nueva=limitar(nueva,0,MAXIMO[i]);
  if(fabs(nueva-salida[i])>.00001){if(!enviar(i,nueva)){fallo();return;}salida[i]=nueva;}
  orden[i]=ref;
 }
}
void loop(){
 unsigned long ahora=millis();if(ahora-ultimoADC>=20)leerSensores();
 for(byte n=0;n<48&&Serial.available();n++){
  char c=Serial.read();if(c=='\r')continue;
  if(c=='\n'){if(!desbordado){linea[usados]='\0';procesar(linea);}usados=0;desbordado=false;}
  else if(!desbordado){if(usados<sizeof(linea)-1)linea[usados++]=c;else{desbordado=true;retener();}}
 }
 ahora=millis();
 actualizar(millis());
 stepAuto();
 // 10 Hz nominal: JSON serial bloqueante a 115200; no prometer 50 Hz efectivos.
 if(millis()-ultimoEstado>=100)estado(0,true,F("TELEMETRIA"),false);
}
