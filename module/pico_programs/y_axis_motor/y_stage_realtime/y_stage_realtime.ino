// CBA-30/PDBA-30F, Pico 2W. No movement on boot, configuration or heartbeat.
// SPEED is single channel: signed position is inferred from commanded direction.
#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <errno.h>

constexpr int F_PIN=14, R_PIN=15, LIMIT_PIN=16, SPEED_PIN=17;
// Operator confirmed: module 2, 15 teeth, 50:1 gearbox, 12 motor SPEED pulses/rev.
constexpr long HARD_MAX_PULSES=2864; // floor(450 / (pi*2*15/(12*50))).
constexpr unsigned long WATCHDOG_MS=250, GOAL_TIMEOUT_MS=300, REPORT_MS=50;
constexpr unsigned long MAX_RUN_MS=10000, REVERSAL_MS=100;
// Accumulate direction-unknown pulses until a verified home or explicit clear.
// Do not reset at every motion/stop: that would hide accumulating position error.
constexpr unsigned int UNCOMMANDED_PULSE_TOLERANCE=10;
unsigned long reversalMs=5000; // Reference bench reversal rest, configured while disabled.
enum Mode {IDLE, POSITION, JOG, HOME, STOPPING};
Mode mode=IDLE;
volatile long positionPulses=0;
volatile unsigned long pulses=0, lastPulseAt=0;
volatile int countDirection=0;
volatile unsigned int uncommandedPulses=0;
bool armed=false, homed=false, configured=false, limitActive=true, wasLimit=true;
bool homeContact=false, goalValid=false, haveCompleted=false;
long maxPulses=0, margin=0, tolerance=0, brakePulses=0, homeMax=0, jogMax=0;
long target=0, completedGoal=0;
unsigned long stallMs=1000, settleMs=200, lastHost=0, lastGoal=0;
unsigned long startedAt=0, stoppedAt=0, startCount=0, jogDeadline=0, lastReport=0;
unsigned long limitClosedAt=0, commandId=0;
int outputDirection=0;
int lastDirection=0;
const char *fault="NONE", *reason="BOOT_DISABLED";
char buffer[160];
size_t used=0;
bool discard=false;

void countPulse(){
  ++pulses;lastPulseAt=millis();
  if(countDirection) positionPulses+=countDirection;
  else if(uncommandedPulses<=UNCOMMANDED_PULSE_TOLERANCE) ++uncommandedPulses;
}
unsigned int uncommandedPulseCount(){noInterrupts();unsigned int p=uncommandedPulses;interrupts();return p;}
long position(){noInterrupts();long p=positionPulses;interrupts();return p;}
unsigned long pulseCount(){noInterrupts();unsigned long p=pulses;interrupts();return p;}
unsigned long pulseTime(){noInterrupts();unsigned long p=lastPulseAt;interrupts();return p;}
unsigned long pulseAge(){
  // Read the IRQ timestamp before sampling the clock. An IRQ can otherwise
  // produce a timestamp newer than a cached loop time, wrapping unsigned age.
  unsigned long at=pulseTime();return millis()-at;
}
void outputsOff(){digitalWrite(F_PIN,LOW);digitalWrite(R_PIN,LOW);outputDirection=0;}
void stop(const char *why){
  outputsOff();
  if(mode!=STOPPING){mode=STOPPING;stoppedAt=millis();}
  reason=why;
}
void fail(const char *why){
  armed=false;goalValid=false;homeContact=false;homed=false;
  if(!strcmp(fault,"NONE"))fault=why;
  stop(why);
}
void replyError(const char *why){
  char line[100];int n=snprintf(line,sizeof(line),"YERR,%s\n",why);
  if(n>0 && Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,n);
}
void report(){
  char line[240];
  unsigned long now=millis();
  unsigned long reverseWait=lastDirection && now-stoppedAt<reversalMs?reversalMs-(now-stoppedAt):0;
  int n=snprintf(line,sizeof(line),"YSTATE,%lu,%ld,%lu,%d,%d,%d,%d,%d,%ld,%lu,%s,%s,%d,%lu\n",
    millis(),position(),pulseCount(),outputDirection,limitActive?1:0,homed?1:0,armed?1:0,
    (int)mode,goalValid?target:LONG_MIN,commandId,fault,reason,lastDirection,reverseWait);
  if(n>0 && n<(int)sizeof(line) && Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,n);
}
void readLimit(){
  bool raw=digitalRead(LIMIT_PIN)==HIGH; // NC opens on contact or broken wire.
  unsigned long now=millis();
  if(raw){limitActive=true;limitClosedAt=now;}
  else{
    if(wasLimit)limitClosedAt=now;
    if(now-limitClosedAt>=50)limitActive=false;
  }
  wasLimit=raw;
}
void run(int direction,Mode next){
  if(outputDirection || mode==STOPPING)return;
  if(direction<0 && limitActive){replyError("LOWER_LIMIT");return;}
  noInterrupts();countDirection=direction;interrupts();
  outputDirection=direction;mode=next;startedAt=millis();startCount=pulseCount();
  lastDirection=direction;
  digitalWrite(direction<0?F_PIN:R_PIN,HIGH);
}
bool integer(const char *s,long &value){
  if(!s || !*s)return false;
  char *end=nullptr;errno=0;long result=strtol(s,&end,10);
  if(*end || errno==ERANGE)return false;
  value=result;return true;
}
void handle(char *line){
  lastHost=millis();
  if(!strcmp(line,"YINFO")){
    if(Serial.availableForWrite()>=12)Serial.println("YHELLO,1");
    // Separate optional diagnostic keeps the existing 15-field YSTATE intact.
    char diagnostic[48];
    int n=snprintf(diagnostic,sizeof(diagnostic),"YNOISE,%u,%u\n",
      uncommandedPulseCount(),UNCOMMANDED_PULSE_TOLERANCE);
    if(n>0 && Serial.availableForWrite()>=n)Serial.write((const uint8_t*)diagnostic,n);
    report();return;
  }
  if(!strcmp(line,"YDISARM")){
    armed=false;goalValid=false;homeContact=false;stop("DISABLED");return;
  }
  if(!strcmp(line,"YSTOP")){
    goalValid=false;homeContact=false;haveCompleted=false;stop("STOP_REQUESTED");return;
  }
  if(!strcmp(line,"YCLEAR")){
    if(mode!=IDLE || outputDirection){replyError("NOT_SETTLED");return;}
    noInterrupts();uncommandedPulses=0;interrupts();
    fault="NONE";armed=false;goalValid=false;reason="FAULT_CLEARED_DISABLED";return;
  }
  if(!strcmp(line,"YARM")){
    if(!configured || strcmp(fault,"NONE") || mode!=IDLE){replyError("ARM_REJECTED");return;}
    armed=true;goalValid=false;haveCompleted=false;reason="ENABLED_NO_GOAL";return;
  }
  char *tokens[12];int size=0;
  for(char *token=strtok(line,",");token && size<12;token=strtok(nullptr,","))tokens[size++]=token;
  long v[10];
  for(int i=1;i<size;++i){
    if(i>10 || !integer(tokens[i],v[i-1])){fail("MALFORMED_NUMBER");return;}
  }
  if(size==11 && !strcmp(tokens[0],"YCFG")){
    if(armed || mode!=IDLE || v[0]<1 || v[0]>HARD_MAX_PULSES ||
       v[1]<1 || v[1]>=v[0] || v[2]<1 || v[2]>=v[0] || v[3]<1 || v[3]>=v[0] ||
       v[4]<250 || v[4]>5000 || v[5]<100 || v[5]>3000 ||
       v[6]<1 || v[6]>HARD_MAX_PULSES || v[7]<1 || v[7]>100 || v[8]<100 || v[8]>10000 || v[9]!=1){
      replyError("CONFIG_REJECTED");return;
    }
    maxPulses=v[0];margin=v[1];tolerance=v[2];brakePulses=v[3];
    stallMs=v[4];settleMs=v[5];homeMax=v[6];jogMax=v[7];reversalMs=v[8];configured=true;
    Serial.println("YCONFIG,OK");return;
  }
  if(!configured || !armed || strcmp(fault,"NONE")){replyError("DISABLED_OR_FAULT");return;}
  if(size==3 && !strcmp(tokens[0],"YGOAL")){
    if(!homed || v[0]<1 || v[1]<0 || v[1]>maxPulses-margin || mode==HOME || mode==JOG){replyError("GOAL_REJECTED");return;}
    if(labs(v[1]-target)>tolerance){
      haveCompleted=false;
      if(mode==POSITION && (v[1]-position())*outputDirection<0)stop("RETARGET_WAIT_FOR_STOP");
    }
    commandId=(unsigned long)v[0];target=v[1];goalValid=true;lastGoal=millis();return;
  }
  if(size==2 && !strcmp(tokens[0],"YHOME")){
    if(mode!=IDLE || limitActive || v[0]<1){replyError("HOME_REQUIRES_IDLE_AND_RELEASED_SWITCH");return;}
    if(lastDirection>0 && millis()-stoppedAt<reversalMs){replyError("WAIT_REVERSAL_REST");return;}
    homed=false;goalValid=false;homeContact=false;haveCompleted=false;commandId=v[0];
    reason="HOMING_TO_LOWER_LIMIT";run(-1,HOME);return;
  }
  if(size==4 && !strcmp(tokens[0],"YJOG")){
    if(mode!=IDLE || v[0]<1 || (v[1]!=-1 && v[1]!=1) || v[2]<20 || v[2]>500 ||
       (v[1]<0 && limitActive) ||
       (homed && (v[1]>0?position()>=maxPulses-margin:position()<=0))){replyError("JOG_REJECTED");return;}
    if(lastDirection && lastDirection!=v[1] && millis()-stoppedAt<reversalMs){replyError("WAIT_REVERSAL_REST");return;}
    commandId=v[0];goalValid=false;homeContact=false;haveCompleted=false;jogDeadline=millis()+v[2];
    reason="BOUNDED_JOG";run(v[1],JOG);return;
  }
  fail("UNKNOWN_COMMAND");
}
void setup(){
  digitalWrite(F_PIN,LOW);digitalWrite(R_PIN,LOW);
  pinMode(F_PIN,OUTPUT);pinMode(R_PIN,OUTPUT);outputsOff();
  pinMode(LIMIT_PIN,INPUT_PULLUP);pinMode(SPEED_PIN,INPUT);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN),countPulse,RISING);
  Serial.begin(115200);lastHost=millis();limitClosedAt=millis();
}
void loop(){
  unsigned long now=millis();bool before=limitActive;readLimit();
  if(outputDirection && (!Serial || now-lastHost>=WATCHDOG_MS))fail("HOST_TIMEOUT");
  if(outputDirection && limitActive && (!before || outputDirection<0)){
    if(mode==HOME && pulseCount()!=startCount){homeContact=true;stop("HOME_CONTACT_SETTLING");}
    else fail("LOWER_LIMIT");
  }
  // Homing ends at the lower limit, not after a fixed duration. Its travel,
  // pulse-stall and host-watchdog bounds are checked independently below.
  if(outputDirection && mode!=HOME && now-startedAt>=MAX_RUN_MS)fail("RUN_TIMEOUT");
  if(outputDirection && now-startedAt>=stallMs && pulseAge()>=stallMs)fail("NO_SPEED_PULSES");
  if(homed && (position() < -tolerance || position()>maxPulses))fail("POSITION_RANGE");
  if(homed && outputDirection>0 && position()>=maxPulses-margin){goalValid=false;stop("UPPER_SOFT_LIMIT");}
  if(mode==HOME && pulseCount()-startCount>=(unsigned long)homeMax)fail("HOME_TRAVEL_LIMIT");
  if(mode==JOG && ((long)(now-jogDeadline)>=0 || pulseCount()-startCount>=(unsigned long)jogMax))stop("JOG_COMPLETE_SETTLING");
  if(mode==POSITION){
    long error=target-position();
    if(!goalValid || now-lastGoal>=GOAL_TIMEOUT_MS){goalValid=false;stop("GOAL_TIMEOUT");}
    else if(error*outputDirection<=max(tolerance,brakePulses)){
      completedGoal=target;haveCompleted=true;stop("TARGET_STOP_COMMAND");
    }
  }
  if(mode==STOPPING){
    // stop() above can set stoppedAt AFTER the cached 'now'. Always take a new
    // clock sample after the stop and after reading the latest pulse timestamp.
    unsigned long pulseAt=pulseTime();
    unsigned long stopNow=millis();
    if(stopNow-stoppedAt>=REVERSAL_MS && stopNow-pulseAt>=settleMs){
      noInterrupts();countDirection=0;interrupts();
      mode=IDLE;
      if(homeContact){
        if(!limitActive)fail("HOME_SWITCH_RELEASED_BEFORE_SETTLE");
        else{
          noInterrupts();positionPulses=0;uncommandedPulses=0;interrupts();
          homed=true;homeContact=false;reason="HOME_COMPLETE";
        }
      }
    }
    if(mode==STOPPING && millis()-stoppedAt>max(3000UL,3*settleMs))fail("FAILED_TO_STOP");
  }
  if(mode==IDLE && !strcmp(fault,"NONE") &&
     uncommandedPulseCount()>UNCOMMANDED_PULSE_TOLERANCE)fail("UNCOMMANDED_SPEED_PULSES");
  if(armed && homed && goalValid && mode==IDLE && now-lastGoal<GOAL_TIMEOUT_MS &&
     (!haveCompleted || labs(target-completedGoal)>tolerance)){
    long error=target-position();
    int direction=error>0?1:-1;
    if(lastDirection && direction!=lastDirection && now-stoppedAt<reversalMs){reason="WAIT_REVERSAL_REST";}
    else if(labs(error)>max(tolerance,brakePulses)){reason="POSITION_TRACKING";run(direction,POSITION);}
  }
  // Bounded work; limit/watchdog logic executes even with malformed input floods.
  for(int n=0;n<96 && Serial.available();++n){
    char c=Serial.read();if(c=='\r')continue;
    if(c=='\n'){
      if(discard)fail("LINE_OVERFLOW");
      else if(used){buffer[used]=0;handle(buffer);}
      used=0;discard=false;
    }else if(used<sizeof(buffer)-1 && !discard)buffer[used++]=c;
    else discard=true;
  }
  if(Serial && now-lastReport>=REPORT_MS){lastReport=now;report();}
}
