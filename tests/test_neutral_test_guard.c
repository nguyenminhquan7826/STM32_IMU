#include "command_guard.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static int send(CommandGuard *g,unsigned n,const char *a,const char *v,int servo,uint32_t ms){
 char payload[96],frame[112];uint32_t seq;
 snprintf(payload,sizeof(payload),"CTL,1,%u,%s,%s,%d",n,a,v,servo);
 snprintf(frame,sizeof(frame),"%s,%04X",payload,Command_CRC(payload,strlen(payload)));
 return CommandGuard_Process(g,frame,ms,&seq);
}
int main(void){
 CommandGuard g;CommandGuard_Init(&g);
 assert(send(&g,1,"ARM","0",75,0)==COMMAND_OK);
 assert(send(&g,2,"RUN","0.03",75,10)==COMMAND_RANGE);
 assert(send(&g,2,"RUN","0",76,10)==COMMAND_RANGE);
 assert(g.armed&&g.speed==0&&g.servo==75&&g.sequence==1&&g.last_ms==0);
 assert(send(&g,2,"RUN","0",75,20)==COMMAND_OK);
 assert(CommandGuard_CheckMeasuredSpeed(&g,.16f));
 assert(!g.armed&&g.speed_fault_latched&&g.speed_faults==1);
 assert(send(&g,3,"RUN","0",75,30)==COMMAND_RANGE);
 assert(send(&g,0,"STOP","0",75,40)==COMMAND_OK);
 assert(send(&g,4,"ARM","0",75,50)==COMMAND_RANGE);
 assert(!g.armed&&g.speed_fault_latched&&g.sequence==2);
 puts("Test-only neutral restriction and persistent latch PASS");
}
