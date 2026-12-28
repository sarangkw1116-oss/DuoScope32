#pragma once
// Low-frequency stepped sine sweep. Compare against the measured bypass level.
namespace Sweep {
int sweepLevel=20; // tenths of a volt
float reference(){return sweepLevel*(1.94f/20.0f);} // estimated bypass amplitude
const int freq[]={1,2,3,4,5,6,8,10,12,15,20,25,32,40,50,63,80,100};
constexpr int total=sizeof(freq)/sizeof(freq[0]);
constexpr float threshold=-3.0103f;
float pp[total],gain[total],fc;
int completed=0,cursor=0;
enum Mode{NORMAL,READY,SETTLE,ACQUIRE,RESULT};
Mode mode=NORMAL;
int savedWave,savedHz,savedAmp,savedOffset;
uint32_t since,until,spacing;
bool active(){return mode==SETTLE || mode==ACQUIRE;}

// Fit ADC = c + a*sin(phase) + b*cos(phase), removing the DC term.
// The phase comes from the same 32-bit accumulator that drives the DAC.
struct Fit {
  double s,c,y,ss,cc,sc,sy,cy;
  int count;
  void push(uint32_t angle,int value){
    float rad=angle*(6.283185307179586/4294967296.0);
    double u=sinf(rad),v=cosf(rad);
    s+=u;c+=v;y+=value;ss+=u*u;cc+=v*v;sc+=u*v;
    sy+=u*value;cy+=v*value;count++;
  }
  float amplitudePP()const{
    if(count<100)return NAN;
    double a=ss-s*s/count,b=cc-c*c/count,d=sc-s*c/count;
    double p=sy-s*y/count,q=cy-c*y/count,det=a*b-d*d;
    if(det<0.01*count*count)return NAN;
    double m=(p*b-d*q)/det,k=(q*a-d*p)/det;
    return 2*volts*sqrt(m*m+k*k);
  }
} fit;
float crossing(float f0,float g0,float f1,float g1){
  if(!(g0>threshold && g1<=threshold))return NAN;
  return f0*powf(f1/f0,(threshold-g0)/(g1-g0));
}
int xAxis(float f){return 2+lroundf(61*log10f(f));}
int yAxis(float g){return limitInt(13-lroundf(g*1.1f),10,53);}
void paint(){
  gen.clearDisplay();gen.setCursor(0,0);
  gen.print("DuoScope32 V4.1 BODE");
  gen.setCursor(0,12);
  if(active()){
    gen.print("SINE ");gen.print(hz);gen.print(" Hz   ");gen.print(completed+1);gen.print("/");gen.print(total);
    gen.setCursor(0,24);gen.print(mode==SETTLE?"Settling":"Sampling");
    gen.setCursor(0,36);gen.print(sweepLevel/10.0,1);gen.print("Vpp DC 1.65V");
  }else{
    gen.print("1-100Hz     OUT OFF");
    gen.setCursor(0,24);gen.print(sweepLevel/10.0,1);gen.print("Vpp Ref~");gen.print(reference(),3);
    gen.setCursor(0,36);
    if(isfinite(fc)){gen.print("RC tau~");gen.print(159.155f/fc,1);gen.print(" ms");}
    else gen.print(mode==READY?"Turn knob for Vpp":"No crossing");
  }
  gen.setCursor(0,52);gen.print(active()?"D27 Stop":"D27 Start  D14 Exit");
  gen.display();
  scope.clearDisplay();scope.setCursor(0,0);
  if(mode==READY)scope.print("MAG dB    0 to -36");
  else if(isfinite(fc)){scope.print("fc~");scope.print(fc,2);scope.print("Hz");}
  else scope.print(active()?"Scanning...":"No valid -3dB point");
  for(int j=0;j<3;j++)for(int y=13;y<=53;y+=4)scope.drawPixel(2+61*j,y,1);
  for(int x=2;x<=124;x+=3){
    scope.drawPixel(x,13,1);scope.drawPixel(x,yAxis(threshold),1);
    scope.drawPixel(x,53,1);
  }
  for(int j=0;j<completed;j++){
    if(!isfinite(gain[j]))continue;
    int x=xAxis(freq[j]),y=yAxis(gain[j]);
    if(j && isfinite(gain[j-1]))scope.drawLine(xAxis(freq[j-1]),yAxis(gain[j-1]),x,y,1);
    scope.drawPixel(x,y,1);
    if(j==cursor)scope.drawLine(x,y-2,x,y+2,1);
  }
  scope.setCursor(0,56);
  if(completed){
    char row[32];
    snprintf(row,sizeof row,"%dHz %.2fV %.1fdB",freq[cursor],pp[cursor],gain[cursor]);
    scope.print(row);
  }else scope.print("1Hz      10     100");
  scope.display();
}
void reset(){
  running=false;updateDAC();completed=cursor=0;fc=NAN;mode=READY;paint();
}
void enter(){
  sweepLevel=amp;oldCLK=digitalRead(18);
  savedWave=wave;savedAmp=amp;savedHz=hz;savedOffset=offsetMv;
  reset();
}
void leave(){
  running=false;wave=savedWave;amp=savedAmp;hz=savedHz;offsetMv=savedOffset;
  updateDAC();mode=NORMAL;valid=false;freeze=false;oldCLK=digitalRead(18);
  drawGen();drawScope();restartCapture();
}
void next(){
  wave=0;amp=sweepLevel;offsetMv=1650;hz=freq[completed];running=true;updateDAC();
  mode=SETTLE;paint();since=millis();
}
void record(){
  int j=completed++;
  pp[j]=fit.amplitudePP();
  gain[j]=pp[j]>0.005f?20*log10f(pp[j]/reference()):NAN;
  if(j && !isfinite(fc) && isfinite(gain[j-1]) && isfinite(gain[j]))
    fc=crossing(freq[j-1],gain[j-1],freq[j],gain[j]);
  Serial.printf("%d,%.5f,%.3f,%d\n",hz,pp[j],gain[j],fit.count);
  cursor=j;
  if(completed<total){next();return;}
  running=false;updateDAC();mode=RESULT;
  Serial.printf("# fc_Hz=%.3f\n",fc);
  paint();
}
void service(){
  uint32_t now=millis();
  bool exitKey=holdKey.poll(14,now)==1;
  bool start=outKey.poll(27,now)==1;
  if(exitKey){leave();return;}
  if(start){
    if(active()){reset();return;}
    completed=cursor=0;fc=NAN;
    Serial.printf("# Set=%.1fVpp estimated_reference=%.3fVpp\n",sweepLevel/10.0,reference());
    Serial.println("Hz,Vpp_est,gain_dB,samples");next();return;
  }
  int clk=digitalRead(18);
  if(mode==READY && !clk && oldCLK){
    sweepLevel=limitInt(sweepLevel+(digitalRead(19)?1:-1),2,25);
    paint();
  }
  if(mode==RESULT && !clk && oldCLK){
    cursor=limitInt(cursor+(digitalRead(19)?1:-1),0,total-1);paint();
  }
  oldCLK=clk;
  if(mode==SETTLE && now-since>=400){
    mode=ACQUIRE;paint();fit=Fit{};
    spacing=1000000UL/(128*hz);until=micros();since=until;
  }
  if(mode!=ACQUIRE){delay(1);return;}
  uint32_t t=micros();
  if(t-since>=3000000UL/hz){record();return;}
  if(int32_t(t-until)<0){if(until-t>2000)delay(1);return;}
  until=t+spacing;
  uint32_t angle=phase;
  fit.push(angle,analogRead(34));
}
}
