#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_SH110X.h>
#include <esp_arduino_version.h>
#include <soc/rtc_io_reg.h>
#include <math.h>

TwoWire bus(1);
Adafruit_SSD1306 gen(128,64,&Wire,-1);
Adafruit_SH1106G scope(128,64,&bus,-1);
const char* names[]={"SINE","SQUARE","TRIANGLE","SAWTOOTH"};

#include <stdint.h>
#include <math.h>
constexpr int N=512;
struct Frame {
  uint16_t raw[N];
  uint32_t t[N];
};
struct Stats {
  int lo=4095,hi=0,trigger=0;
  float rms=0,frequency=0;
};
constexpr float volts=3.3f/4095;
Stats analyse(const Frame &a,bool falling){
  Stats r;
  double squares=0;
  for(int v:a.raw){
    if(v<r.lo)r.lo=v;
    if(v>r.hi)r.hi=v;
    squares+=v*v;
  }
  r.rms=sqrt(squares/N)*volts;
  int span=r.hi-r.lo,mid=(r.hi+r.lo)/2;
  if(span<90)return r;
  bool armed=false;
  int edges=0;
  double first=0,last=0;
  for(int i=1;i<N;i++){
    int sign=falling?-1:1;
    int p=(a.raw[i-1]-mid)*sign,v=(a.raw[i]-mid)*sign;
    if(p < -span/8)armed=true;
    if(armed && p<0 && v>=0){
      armed=false;
      last=double(a.t[i-1]-a.t[0])+double(-p)*(a.t[i]-a.t[i-1])/(v-p);
      if(!edges){first=last;r.trigger=i;}
      edges++;
    }
  }
  if(edges>=2 && last>first)r.frequency=(edges-1)*1000000.0/(last-first);
  return r;
}

int wave=0,hz=20,amp=20,offsetMv=1650,duty=50;
int limitInt(int x,int l,int h){return x<l?l:x>h?h:x;}
float shape(int i){
  float x=i/256.0f;
  if(wave==0)return sinf(6.2831853f*x);
  if(wave==1)return 100*i<256*duty?1:-1;
  if(wave==2)return 1-4*fabsf(x-0.5f);
  return 2*i/255.0f-1;
}
uint8_t sampleCode(int i){
  return lroundf((offsetMv+shape(i)*amp*50)*255/3300);
}
void clampOffset(){
  offsetMv=limitInt(offsetMv,400+amp*50,2900-amp*50);
}

int field=0,scopeField=0,stepIndex=0,timeIndex=0,voltIndex=0;
bool onScope=false,freeze=false,falling=false;
const int jumps[]={1,10,100};
const int timeUs[]={0,250,500,1000,2000,5000,10000,20000,50000,100000,200000};
const float vDiv[]={0,0.05f,0.1f,0.2f,0.5f,1.0f};
bool running=false;
uint8_t table[2][256];
volatile int bank=0;
volatile uint32_t stepSize=0;
volatile uint32_t phase=0;
portMUX_TYPE lockDAC=portMUX_INITIALIZER_UNLOCKED;
hw_timer_t *clockDAC;

void IRAM_ATTR tickDAC(){
  portENTER_CRITICAL_ISR(&lockDAC);
  uint32_t v=table[bank][phase>>24];
  phase+=stepSize;
  REG_SET_FIELD(RTC_IO_PAD_DAC1_REG,RTC_IO_PDAC1_DAC,v);
  portEXIT_CRITICAL_ISR(&lockDAC);
}

void updateDAC(){
  int b=1-bank;
  for(int i=0;i<256;i++)
    table[b][i]=running ? sampleCode(i) : 0;
  uint32_t inc=((uint64_t(hz)<<32)+20000)/40000;
  portENTER_CRITICAL(&lockDAC);
  bank=b;
  stepSize=running ? inc : 0;
  if(!running) phase=0;
  portEXIT_CRITICAL(&lockDAC);
}

Frame frames[2];
int shown=0,n=0;
bool valid=false;
uint32_t nextSample,periodUs;
void restartCapture(){
  n=0;
  // At least four nominal cycles, or longer for manual time scales.
  periodUs=limitInt(1000000/(120*hz),50,10000);
  int manual=(timeUs[timeIndex]*8+399)/400;
  if(manual>int(periodUs))periodUs=manual;
  nextSample=micros();
}
void drawGen(){
  gen.clearDisplay();gen.setCursor(0,0);
  gen.print(onScope?"  GEN":"* GEN");
  gen.print(running?"         OUT ON":"        OUT OFF");
  char rows[6][22];
  snprintf(rows[0],22,"Wave   %s",names[wave]);
  snprintf(rows[1],22,"Freq   %d Hz",hz);
  snprintf(rows[2],22,"Level  %.1f Vpp",amp/10.0);
  snprintf(rows[3],22,"Center %.2f V",offsetMv/1000.0);
  snprintf(rows[4],22,"Step   %d Hz",jumps[stepIndex]);
  snprintf(rows[5],22,"Duty   %d%%",duty);
  int start=field<3?0:3;
  for(int j=start;j<start+3;j++){
    gen.setCursor(0,11+10*(j-start));
    gen.print(!onScope && j==field?"> ":"  ");
    gen.print(j==5 && wave!=1?"Duty  square only":rows[j]);
  }
  int prev=53;
  for(int x=0;x<128;x++){
    int y=63-sampleCode((4*x)&255)*22/255;
    if(x)gen.drawLine(x-1,prev,x,y,1);
    prev=y;
  }
  gen.display();
}

void drawScope(){
  scope.clearDisplay();scope.setCursor(0,0);
  scope.print(onScope?"*":" ");
  scope.print(freeze?"HOLD ":"LIVE ");
  const Frame &a=frames[shown];
  if(!valid){scope.print("Waiting");scope.display();return;}
  Stats r=analyse(a,falling);
  char line[32];
  float f=r.frequency;
  if(f>0)snprintf(line,sizeof line,"%.1fHz",f);
  else snprintf(line,sizeof line,"FREE");
  scope.print(line);
  scope.print(falling?" FALL":" RISE");
  scope.setCursor(0,9);
  if(onScope && scopeField==0){
    scope.print(">Time/div ");
    if(timeIndex)scope.print(timeUs[timeIndex]/1000.0,2);
    scope.print(timeIndex?"ms":"Auto");
  }else if(onScope && scopeField==1){
    scope.print(">Volt/div ");
    if(voltIndex)scope.print(vDiv[voltIndex],2);
    else scope.print("Auto");
  }else if(onScope && scopeField==2){
    scope.print(">Edge ");scope.print(falling?"Falling":"Rising");
  }else if(onScope && scopeField==3){
    snprintf(line,sizeof line,"L%.2f H%.2f V~",r.lo*volts,r.hi*volts);
    scope.print(line);
  }else if(onScope && scopeField==4){
    if(f>0){scope.print("Period ");scope.print(1000/f,2);scope.print("ms");}
    else scope.print("Period --");
  }else{
    snprintf(line,sizeof line,"%.2fVpp %.2fVrms~",(r.hi-r.lo)*volts,r.rms);
    scope.print(line);
  }
  // Eight horizontal and four vertical divisions, centred on midrange.
  for(int x=0;x<128;x+=4)for(int y=20;y<=60;y+=10)scope.drawPixel(x,y,1);
  for(int x=0;x<128;x+=16)for(int y=20;y<=60;y+=4)scope.drawPixel(x,y,1);
  uint32_t width=timeIndex?8*timeUs[timeIndex]:(f>0?uint32_t(2000000/f):a.t[N-1]-a.t[0]);
  if(!width)width=1;
  int begin=r.trigger;
  if(a.t[N-1]-a.t[begin]<width)begin=0;
  float span=voltIndex?4*vDiv[voltIndex]:fmaxf(0.12f,1.12f*(r.hi-r.lo)*volts);
  int px=0,py=40;
  for(int i=begin;i<N;i++){
    float pos=(a.t[i]-a.t[begin])*127.0f/width;
    int x=int(fminf(pos,10000));
    int y=limitInt(40-lroundf((a.raw[i]-(r.lo+r.hi)*0.5f)*volts*40/span),20,60);
    if(i>begin)scope.drawLine(px,py,x,y,1);
    if(x>=127)break;
    px=x;py=y;
  }
  scope.display();
}

struct Button {
  bool raw=false,down=false;
  uint32_t changed=0;
  int poll(int pin,uint32_t now){
    bool key=digitalRead(pin)==LOW;
    if(key!=raw){raw=key;changed=now;}
    if(raw!=down && now-changed>=25){down=raw;return down?1:-1;}
    return 0;
  }
} knob,outKey,holdKey;
int oldCLK;
#include "Sweep.h"
bool waitRelease=false;
void controls(){
  static bool held=false,pending=false;
  static uint32_t downAt=0,released=0;
  uint32_t now=millis();
  static uint32_t holdStart=0;
  int action=holdKey.poll(14,now);
  if(action==1)holdStart=now;
  if(waitRelease){if(!holdKey.down)waitRelease=false;return;}
  if(holdKey.down && now-holdStart>=1200){
    pending=false;held=true;waitRelease=true;Sweep::enter();return;
  }
  bool refresh=false,output=outKey.poll(27,now)==1,hold=action==-1;
  int event=knob.poll(23,now);
  if(event==1){held=false;downAt=now;}
  if(knob.down && !held && now-downAt>=800){
    held=true;pending=false;
    if(onScope)hold=true;else output=true;
  }
  if(event==-1 && !held){
    if(pending){pending=false;onScope=!onScope;refresh=true;}
    else{pending=true;released=now;}
  }
  if(pending && !knob.down && now-released>=320){
    pending=false;
    if(onScope)scopeField=(scopeField+1)%6;
    else field=(field+1)%(wave==1?6:5);
    refresh=true;
  }
  if(output){running=!running;updateDAC();refresh=true;}
  if(hold && valid){freeze=!freeze;refresh=true;}
  int clk=digitalRead(18);
  if(!clk && oldCLK && !knob.down && !pending){
    int d=digitalRead(19)?1:-1;
    if(onScope){
      if(scopeField==0)timeIndex=limitInt(timeIndex+d,0,10);
      else if(scopeField==1)voltIndex=limitInt(voltIndex+d,0,5);
      else if(scopeField==2)falling=d<0;
      else scopeField=3+(scopeField-3+d+3)%3;
    }else{
      if(field==0)wave=(wave+d+4)%4;
      if(field==1)hz=limitInt(hz+d*jumps[stepIndex],1,1000);
      if(field==2)amp=limitInt(amp+d,2,25);
      if(field==3)offsetMv+=50*d;
      if(field==4)stepIndex=limitInt(stepIndex+d,0,2);
      if(field==5)duty=limitInt(duty+5*d,10,90);
      clampOffset();updateDAC();
    }
    refresh=true;
  }
  oldCLK=clk;
  if(refresh){drawGen();drawScope();restartCapture();}
}
void setup(){
  Serial.begin(115200);
  for(int pin : {18,19,23,27,14}) pinMode(pin,INPUT_PULLUP);
  oldCLK=digitalRead(18);
  dacWrite(25,0);
  analogReadResolution(12);
  analogSetPinAttenuation(34,ADC_11db);
  Wire.begin(21,22);
  bus.begin(32,33,100000);
  delay(200);
  bus.beginTransmission(0x3C);
  int addr=bus.endTransmission()==0?0x3C:0x3D;
  if(!gen.begin(SSD1306_SWITCHCAPVCC,0x3C,true,false) ||
     !scope.begin(addr,true)){
    Serial.println("OLED error");
    while(true) delay(1000);
  }
  gen.setTextColor(1);scope.setTextColor(1);
  updateDAC();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  clockDAC=timerBegin(1000000);
#else
  clockDAC=timerBegin(0,80,true);
#endif
  if(!clockDAC){
    Serial.println("Timer error");
    while(true) delay(1000);
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  timerAttachInterrupt(clockDAC,&tickDAC);
  timerAlarm(clockDAC,25,true,0);
#else
  timerAttachInterrupt(clockDAC,&tickDAC,true);
  timerAlarmWrite(clockDAC,25,true);
  timerAlarmEnable(clockDAC);
#endif
  drawGen();
  drawScope();
  restartCapture();
}

void loop(){
  if(Sweep::mode!=Sweep::NORMAL){Sweep::service();return;}
  controls();
  if(Sweep::mode!=Sweep::NORMAL)return;
  if(freeze){delay(1);return;}
  uint32_t now=micros();
  if(int32_t(now-nextSample)<0){
    if(nextSample-now>2000)delay(1);
    return;
  }
  Frame &a=frames[1-shown];
  a.t[n]=now;
  a.raw[n++]=analogRead(34);
  nextSample=now+periodUs;
  if(n==N){
    shown=1-shown;valid=true;
    drawScope();
    Stats r=analyse(a,falling);
    Serial.printf("Fs=%.0f Hz F=%.2f Hz Vpp~=%.3f RMS~=%.3f\n",
      (N-1)*1e6/(a.t[N-1]-a.t[0]),r.frequency,(r.hi-r.lo)*volts,r.rms);
    delay(1);restartCapture();
  }
}
