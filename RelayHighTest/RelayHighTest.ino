// D11 高电平单测。断开气阀电源，不接舵机控制。115200，发 T，持续 2 秒后自动关闭。
const byte relay=11;
bool active=false;
unsigned long started=0,lastInfo=0;
void setup(){
  digitalWrite(relay,LOW);
  pinMode(relay,OUTPUT);
  Serial.begin(115200);
  Serial.println(F("D11 LOW. Send T for 2s HIGH."));
}
void loop(){
  while(Serial.available()){
    char c=Serial.read();
    if((c=='T'||c=='t')&&!active){
      digitalWrite(relay,HIGH);active=true;started=millis();
      Serial.println(F("D11 HIGH 2s"));
    }
    if(c=='!'){digitalWrite(relay,LOW);active=false;Serial.println(F("D11 LOW"));}
  }
  if(active&&millis()-started>=2000){
    digitalWrite(relay,LOW);active=false;Serial.println(F("D11 LOW"));
  }
  if(millis()-lastInfo>=2000){
    lastInfo=millis();
    Serial.println(active?F("TEST D11 HIGH"):F("READY D11 LOW. Send T"));
  }
}