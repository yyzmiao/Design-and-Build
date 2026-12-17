// ArmTeach | Arduino Uno R3 + Servo | 115200 baud, LF
// 单文件示教固件。引脚、起始角、限位由电脑界面发送。启动不 attach，不控制气阀。
// 位置表示 Servo.write 的整数指令角，不能读回舵机轴的物理角度。
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

Servo joint[3];
int pinNo[3],lo[3],hi[3],cur[3],goal[3];
int mask=0, intervalMs=80;
bool locked=false,invalidLine=false;
unsigned long lastBeat=0,lastStep=0,lastReport=0;
char buf[86];
byte used=0;

void reportPos(){
  Serial.print(F("POS ")); Serial.print(mask); Serial.print(' '); Serial.print(locked?1:0);
  for(byte i=0;i<3;i++){Serial.print(' ');Serial.print(cur[i]);}
  for(byte i=0;i<3;i++){Serial.print(' ');Serial.print(goal[i]);}
  Serial.println(); lastReport=millis();
}
void freezeArm(){
  for(byte i=0;i<3;i++)goal[i]=cur[i];
  locked=mask!=0;
  reportPos(); // 保持上一次脉冲，软件暂停不能代替硬件停机
}
bool readCommand(){
  char *op=strtok(buf," ");
  if(!op)return true;
  int v[14];byte n=0;
  for(char *q=strtok(NULL," ");q;q=strtok(NULL," ")){
    if(n>=14||strlen(q)>3||strspn(q,"0123456789")!=strlen(q))return false;
    v[n++]=atoi(q);
  }
  if(!strcmp(op,"HELLO")&&!n){
    if(mask)freezeArm();
    Serial.print(F("ARMTEACH1 "));Serial.println(mask);return true;
  }
  if(!strcmp(op,"HOLD")&&!n){freezeArm();return true;}
  // ARM mask ms pin0 min0 start0 max0 pin1 ... pin2 ...
  if(!strcmp(op,"ARM")&&n==14&&!mask){
    if(v[0]<1||v[0]>7||v[1]<40||v[1]>200)return false;
    for(byte i=0;i<3;i++){
      int k=2+i*4;
      if(v[k]<2||v[k]>12||v[k+1]>=v[k+3]||v[k+3]>180||
         v[k+2]<v[k+1]||v[k+2]>v[k+3])return false;
      for(byte j=0;j<i;j++)if(v[k]==v[2+j*4])return false;
    }
    intervalMs=v[1]; mask=v[0]; locked=false;
    for(byte i=0;i<3;i++){
      int k=2+i*4;
      pinNo[i]=v[k];lo[i]=v[k+1];hi[i]=v[k+3];cur[i]=goal[i]=v[k+2];
      if(mask&(1<<i)){
        // 先预置第一个脉宽，避免先输出库默认值。与普通 Servo.write 映射一致。
        joint[i].writeMicroseconds(544L+1856L*cur[i]/180);
        joint[i].attach(pinNo[i]);joint[i].write(cur[i]);
      }
    }
    lastBeat=lastStep=millis();reportPos();return true;
  }
  if(!mask)return false;
  if(!strcmp(op,"PING")&&!n){lastBeat=millis();return true;}
  if(!strcmp(op,"RESUME")&&!n&&locked){
    lastBeat=lastStep=millis();locked=false;reportPos();return true;
  }
  if(!strcmp(op,"SET")&&n==3&&!locked){
    for(byte i=0;i<3;i++)
      if(v[i]<lo[i]||v[i]>hi[i]||(!(mask&(1<<i))&&v[i]!=cur[i]))return false;
    for(byte i=0;i<3;i++)goal[i]=v[i];
    return true;
  }
  return false;
}
void setup(){
  Serial.begin(115200);
  Serial.println(F("ARMTEACH1 0"));
}
void loop(){
  // 心跳超时先丢弃旧目标，恢复通信也不会接着跑。
  if(mask&&!locked&&millis()-lastBeat>650)freezeArm();
  for(byte count=0;count<48&&Serial.available();count++){
    char c=Serial.read();
    if(c=='!'){used=0;invalidLine=true;freezeArm();continue;}
    if(c=='\n'||c=='\r'){
      buf[used]=0;
      if(invalidLine||(used&&!readCommand())){
        if(mask&&!locked)freezeArm();
        if(used)Serial.println(F("ERR"));
      }
      invalidLine=false;used=0;
    }else if(c>=32&&c<=126&&used<sizeof(buf)-1)buf[used++]=c;
    else invalidLine=true;
  }
  if(!mask)return;
  if(!locked&&millis()-lastStep>=(unsigned long)intervalMs){
    lastStep=millis();
    for(byte i=0;i<3;i++)if((mask&(1<<i))&&cur[i]!=goal[i]){
      cur[i]+=(goal[i]>cur[i])?1:-1;
      joint[i].write(cur[i]);
    }
  }
  if(millis()-lastReport>=100)reportPos();
}
