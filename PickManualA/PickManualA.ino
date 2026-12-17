// PickABC | Arduino Uno R3 + Servo | Mixly 115200，换行或 CRLF
// 手动将空臂定位到 A (69/159/149)，确认能稳住。首次 G 先吸附，抬升时才接管舵机。
// G 完整一次，DRY 空跑一次，TEST 仅测试继电器 2 秒。结束停 A，下一次从 A 开始。
// ! 保持当前角度和阀指令，RESUME 继续。暂停后先支撑物件再发 RELEASE 放开并锁定。
// 非自锁继电器模块 IN 接 D11，高电平吸合，常开触点。阀得电吸附、失电释放。
#include <Servo.h>
#include <string.h>
Servo joint[3];
const byte pins[]={3,5,6};
const byte relay=11;
const unsigned long stepMs=65, settleMs=500, suckMs=1200, releaseMs=800;
enum Point { A_POS,A_UP,B_POS,B_UP,C_POS,C_UP,A_REST };
// 接触点的 D5 下压余量，单位为度。某点改为 0 即恢复原高度。
// A 使用示教角，只有 B、C 额外下压。
const byte pressB=6, pressC=6;
static_assert(pressB<=6 && pressC<=6,"Check contact offsets");
const byte angle[][3]={
  {69,159,149}, // A
  {69,170,149}, // A UP
  {90,142-pressB,73},  // B
  {90,156,73},  // B UP
  {96,148-pressC,126}, // C
  {96,165,126}, // C UP
  {69,159,149}  // A 待机
};
enum Action { PASS, PICK, DROP, FINISH };
struct Waypoint { byte point, action; };
const Waypoint route[]={
  {A_POS,PICK},{A_UP,PASS},
  {B_UP,PASS},{B_POS,DROP},{B_UP,PASS},
  {B_POS,PICK},{B_UP,PASS},
  {C_UP,PASS},{C_POS,DROP},{C_UP,PASS},
  {A_UP,PASS},{A_REST,FINISH}
};
enum State { READY, TESTING, MOVING, SETTLE, DWELL, DONE, ABORTED };
State state=READY,prevState=READY;
bool paused=false,dry=false,on=false;
unsigned long since=0,pausedAt=0,info=0;
bool engaged=false;
byte indexNow=0,k=0,span=0;
char buf[16];
byte used=0;
bool bad=false;

void setValve(bool active){
  on=active;
  digitalWrite(relay,active?HIGH:LOW);
}
void report(){
  Serial.print(F("ABC ManualA | D11 "));
  Serial.print(on?F("HIGH "):F("LOW "));
  if(paused)Serial.print(F("HOLD "));
  if(state==READY)Serial.println(F("READY: manually align A 69 159 149"));
  else if(state==DONE)Serial.println(F("DONE at A"));
  else if(state==ABORTED)Serial.println(F("ABORTED"));
  else if(state==TESTING)Serial.println(F("TEST"));
  else{
    Serial.print(dry?F("DRY "):F("RUN "));
    Serial.print(F("P"));Serial.println((int)indexNow);
  }
}
void startRun(bool empty){
  dry=empty;setValve(false);
  // 初次启动不发定位命令，假设已在 A 点。后续轮次从上一轮 A 待机点开始。
  indexNow=0;state=SETTLE;
  since=millis();report();
}
void nextMove(){
  if(indexNow+1>=sizeof(route)/sizeof(route[0]))return;
  byte src=route[indexNow].point;
  ++indexNow; byte dst=route[indexNow].point;
  k=0;span=1;
  for(byte j=0;j<3;j++){
    int d=abs((int)angle[dst][j]-angle[src][j]);
    if(d>span)span=d;
  }
  state=MOVING;since=millis();
}
void moveTick(){
  byte src=route[indexNow-1].point;
  byte dst=route[indexNow].point;
  ++k;
  for(byte j=0;j<3;j++){
    int a=angle[src][j], diff=(int)angle[dst][j]-a;
    int shift=(abs(diff)*k+span/2)/span;
    int target=a+(diff<0?-shift:shift);
    if(!engaged){
      // 首个脉冲对应第一步抬升，避开 Servo 默认中位。
      joint[j].writeMicroseconds(544L+1856L*target/180);
      joint[j].attach(pins[j]);
    }
    joint[j].write(target);
  }
  engaged=true;
  if(k<span)return;
  byte action=route[indexNow].action;
  if(action==PASS)nextMove();
  else if(action==FINISH){setValve(false);state=DONE;report();}
  else {state=SETTLE;since=millis();}
}
void hold(){
  if(state==TESTING){setValve(false);state=prevState;report();return;}
  if(paused||state==READY||state==DONE||state==ABORTED)return;
  paused=true;pausedAt=millis();report();
}
void command(){
  if(!strcmp(buf,"?")){report();return;}
  if(!strcmp(buf,"STOP")){hold();return;}
  if(paused){
    if(!strcmp(buf,"RESUME")){since+=millis()-pausedAt;paused=false;report();}
    else if(!strcmp(buf,"RELEASE")){setValve(false);state=ABORTED;paused=false;report();}
    return;
  }
  if(state!=READY&&state!=DONE){report();return;}
  if(!strcmp(buf,"TEST")){
    prevState=state;state=TESTING;setValve(true);since=millis();report();
  }else if(!strcmp(buf,"G"))startRun(false);
  else if(!strcmp(buf,"DRY"))startRun(true);
  else report();
}
void setup(){
  setValve(false);pinMode(relay,OUTPUT);Serial.begin(115200);
  Serial.println(F("ABC ManualA D11 active HIGH. G / DRY / TEST / ! / RESUME / ?"));
  report();
}
void loop(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='!'){used=0;bad=false;hold();continue;}
    if(c=='\n'||c=='\r'){
      buf[used]=0;if(used&&!bad)command();used=0;bad=false;
    }else if(used<sizeof(buf)-1)buf[used++]=(c>='a'&&c<='z')?c-32:c;
    else bad=true;
  }
  if(millis()-info>=2000){info=millis();report();}
  if(paused)return;
  unsigned long dt=millis()-since;
  switch(state){
    case TESTING:
      if(dt>=2000){setValve(false);state=prevState;report();}break;
    case MOVING:
      if(dt>=stepMs){since=millis();moveTick();}break;
    case SETTLE:
      if(dt>=settleMs){
        setValve(!dry&&route[indexNow].action==PICK);
        state=DWELL;since=millis();report();
      }
      break;
    case DWELL:
      if(dt>=(route[indexNow].action==PICK?suckMs:releaseMs))nextMove();
      break;
    default:break;
  }
}