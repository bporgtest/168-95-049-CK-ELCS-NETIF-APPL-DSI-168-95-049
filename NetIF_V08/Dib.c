/*
|==========================================================
|   DIB.C  -  DIB Utility Routines
|==========================================================
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_can.h"
#include "inc/hw_types.h"
#include "driverlib/can.h"
#include "driverlib/debug.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/sysctl.h"
#include "utils/uartstdio.h"
#include "utils/uartstdio.h"
#include "utils/lwiplib.h"

#include "NetIF.h"
#include "CanTask.h"
#include "ConsoleTask.h"
#include "DevSvr.h"

#define DIB_C
#include "Dib.h"
#undef DIB_C

// External Globals
extern unsigned short DB1_Rx_Cnt[NUM_DIB_CH];    // number of messages received
extern unsigned short DB1_ok[NUM_DIB_CH];
extern unsigned short DB2_Rx_Cnt[NUM_DIB_CH];    // number of messages received
extern unsigned short DB2_ok[NUM_DIB_CH];
extern unsigned short DB3_Rx_Cnt[NUM_DIB_CH];    // number of messages received
extern unsigned short DB3_ok[NUM_DIB_CH];
extern unsigned short DB4_Rx_Cnt[NUM_DIB_CH];    // number of messages received
extern unsigned short DB4_ok[NUM_DIB_CH];



//------------------------------------------------------------------------------
//
// dib_cmd() - SIB console command handler.
//
// dib                    : show all DIB status
// dib <ch>               : show <ch> DIB status
// dib <ch> vers          : show <ch> DIB Version
// dib <ch> cap           : show <ch> DIB Capablilites
// dib <ch> name          : show <ch> DIB Name
// dib <ch> can           : show <ch> DIB CAN stat
// dib <ch> cfg           : show <ch> DIB CFG
// dib ?                  : show DIB command help
//------------------------------------------------------------------------------
int dib_cmd(int argc, char *argv[])
{
    long ltemp;
    unsigned short ch;
    int shw_help;

    shw_help = 0;

    // most commands include <ch> number
    if(argc >= 2) {
        if(!(strcasecmp(argv[1], "?"))){
            shw_help = 1;
        }
        else {  // decode <ch>
            ltemp = strtol(argv[1], NULL, 0);
            if(ltemp >= 1 && ltemp <= 16) {
                ch = ltemp-1;  // index 0..15
            }
            else {
                shw_help = 1;
            }
        }
    }

    if(shw_help){
        // skip cmd decode
    }
    else if(argc >= 3){   // two or more parameters
        if(!(strcasecmp(argv[2], "ver"))){
            console_newline();
            dib_shw_ver(ch);
        }
        else if(!(strcasecmp(argv[2], "name"))){
            console_newline();
            dib_shw_name(ch);
        }
        else if(!(strcasecmp(argv[2], "cap"))){
            console_newline();
            dib_shw_cap(ch);
        }
        else if(!(strcasecmp(argv[2], "can"))){
            console_newline();
            dib_shw_can(ch);
        }
        else if(!(strcasecmp(argv[2], "cfg"))){
            console_newline();
            dib_shw_cfg(ch);
        }
        else {
            shw_help = 1;
        }
    }
    else if(argc == 2){
        // show DIB status for selected <ch>
        dib_shw_stat(ch);
        console_newline();
    }
    else {  // show all
        for(ch=0; ch<16; ch++){
            dib_shw_stat(ch);
        }
        console_newline();
    }

    if(shw_help){
    	console_printf("dib                  : show DIB Status for all \n");
    	console_printf("dib <ch>             : show DIB Status for <1-16>\n");
    	console_printf("dib <ch> cap         : show DIB Capabilities for <1-16>\n");
    	console_printf("dib <ch> cfg         : show DIB Configuration for <1-16>\n");
    	console_printf("dib <ch> ver         : show DIB Version for <1-16>\n");
    	console_printf("dib <ch> name        : show DIB Name for <1-16>\n");
    	console_printf("dib <ch> can         : show DIB CAN stat for <1-16>\n");
    	console_printf("dib ?                : show help\n");
    }

    //
    // Return success.
    //
    return(0);
}

/*
|----------------------------------------------------------------
|   DIB_CFG_CMD()  -  CFG Command Handler
|
|   cfg                : show cfg for all ch
|   cfg <ch>           : show cfg for one ch
|----------------------------------------------------------------
*/
int dib_cfg_cmd(int argc, char *argv[])
{
    long ltemp;
    unsigned short ch;
    int shw_help;

    shw_help = 0;

    if(argc >= 2) {
        if(!(strcasecmp(argv[1], "?"))){
            shw_help = 1;
        }
        else if(!(strcasecmp(argv[1], "set"))){
            // Test setting of Port Config
            for(ch=0; ch<NUM_DIB_CH; ch++){
                tds_port_cfg[ch].cfg_id = dib_port_cfg[ch].cfg_id + 1;
                tds_port_cfg[ch].cfg_escap = dib_port_cfg[ch].cfg_escap + 1;
                tds_port_cfg[ch].cfg_lkcap = dib_port_cfg[ch].cfg_lkcap + 1;
                tds_port_cfg[ch].cfg_rsv1 = dib_port_cfg[ch].cfg_rsv1 + 1;
                tds_port_cfg[ch].cfg_rsv2 = dib_port_cfg[ch].cfg_rsv2 + 1;
            }
            tds_new_cfg = 1;  // trigger action
        }
        else {  // decode <ch>
            ltemp = strtol(argv[1], NULL, 0);
            if(ltemp >= 1 && ltemp <= 16) {
                ch = ltemp-1;  // index 0..15
                // show DIB status for selected <ch>
                console_newline();
                dib_shw_cfg(ch);
            }
            else {
                shw_help = 1;
            }
        }
    }
    else if(argc < 2) {  // show all
        for(ch=0; ch<16; ch++){
            console_newline();
            dib_shw_cfg(ch);
        }
        console_newline();
    }
    else {
        shw_help = 1;
    }

    if(shw_help){
    	console_printf("cfg                  : show CONFIG for all \n");
    	console_printf("cfg <ch>             : show CONFIG for <1-16>\n");
    	console_printf("cfg ?                : show help\n");
    }

    //
    // Return success.
    //
    return(0);
}



/*
|----------------------------------------------------------------
|  SHW_DIB_CH()  -  show SIB Channel
|----------------------------------------------------------------
*/
void dib_shw_ch(unsigned ch)
{
	console_printf("DIB[%2u] ", ch+1);
}

/*
|----------------------------------------------------------------
|  DIB_SHW_STAT()  -  show all DIB status for <ch>
|----------------------------------------------------------------
*/
void dib_shw_stat(unsigned ch){
    console_newline();
    dib_shw_ch(ch);
    dib_shw_id(ch);
    dib_shw_es(ch);
    dib_shw_lk(ch);
    dib_shw_dio(ch);
    dib_shw_comm(ch);
    dib_shw_devst(ch);
    dib_shw_fault(ch);
    dib_shw_les(ch);
    dib_shw_llk(ch);
    dib_shw_ready(ch);
    dib_shw_cfg_valid(ch);
}

/*
|----------------------------------------------------------------
|  DIB_SHW_CAP()  -  show all DIB CAP for <ch>
|----------------------------------------------------------------
*/
void dib_shw_cap(unsigned ch){
    dib_shw_ch(ch);
    dib_shw_escap(ch);
    dib_shw_lkcap(ch);
    dib_shw_rcap1(ch);
    dib_shw_rcap2(ch);
    dib_shw_rcap3(ch);
    dib_shw_rcap4(ch);

}

/*
|----------------------------------------------------------------
|  DIB_SHW_CFG()  -  show all DIB Config for <ch>
|----------------------------------------------------------------
*/
void dib_shw_cfg(unsigned ch){
    dib_shw_ch(ch);
    console_printf(" cfgid:%4u escap:%02Xh lkcap:%02Xh r1:%04Xh r2:%04Xh",
            dib_port_cfg[ch].cfg_id, dib_port_cfg[ch].cfg_escap, dib_port_cfg[ch].cfg_lkcap,
            dib_port_cfg[ch].cfg_rsv1, dib_port_cfg[ch].cfg_rsv2
            );
}

/*
|----------------------------------------------------------------
|  DIB_SHW_CAN()  -  show all DIB comm status for <ch>
|----------------------------------------------------------------
*/
void dib_shw_can(unsigned ch){
    dib_shw_ch(ch);
    console_printf(" 1ok:%u Rx1:%3u", DB1_ok[ch], DB1_Rx_Cnt[ch]);
    console_printf(" Rx2:%3u", DB2_Rx_Cnt[ch]);
    console_printf(" Rx3:%3u", DB3_Rx_Cnt[ch]);
    console_printf(" Rx4:%3u", DB4_Rx_Cnt[ch]);
}

/*
|---------------------------------------------------------------
|   DIB_SHW_VER() - show EC Version
|---------------------------------------------------------------
*/
void dib_shw_ver(unsigned ch){
    dib_shw_ch(ch);
    console_printf(" Vers %u.%02u - %d/%02d/%02d  serno:%u",
        dib_vers[ch].major,
        dib_vers[ch].minor,
        dib_vers[ch].month,
        dib_vers[ch].day,
        dib_vers[ch].year,
        dib_vers[ch].serno
        );
}



/*
|---------------------------------------------------------------
|   DIB_SHW_NAME()
|---------------------------------------------------------------
*/
void dib_shw_name(unsigned ch)
{
    dib_shw_ch(ch);
    console_printf(" Name:[%s]", dib_cfg[ch].name);
}

/*
|---------------------------------------------------------------
|   DIB status prints
|---------------------------------------------------------------
*/
void dib_shw_id(unsigned ch){
	console_printf(" id:%4u", dib_cfg[ch].id);
}

void dib_shw_es(unsigned ch){
	console_printf(" est:%02Xh", dib_stat[ch].es_stat);
}

void dib_shw_lk(unsigned ch){
	console_printf(" lkst:%02Xh", dib_stat[ch].lk_stat);
}

void dib_shw_dio(unsigned ch){
	console_printf(" dio:%02Xh", dib_stat[ch].dio_stat);
}

void dib_shw_comm(unsigned ch){
	console_printf(" com:%02Xh", dib_stat[ch].comm_stat);
}

void dib_shw_devst(unsigned ch){
	console_printf(" dst:%u", dib_stat[ch].devst);
}

void dib_shw_fault(unsigned ch){
	console_printf(" flt:%u", dib_stat[ch].fault);
}

void dib_shw_les(unsigned ch){
	console_printf(" les:%u", dib_stat[ch].loc_estop);
}

void dib_shw_llk(unsigned ch){
	console_printf(" llk:%u", dib_stat[ch].loc_lock);
}

void dib_shw_link(unsigned ch){
	console_printf(" link:%u", dib_stat[ch].link);
}

void dib_shw_ready(unsigned ch){
	console_printf(" rdy:%u", dib_stat[ch].ready);
}

void dib_shw_cfg_valid(unsigned ch){
	console_printf(" cfg_valid:%u", dib_stat[ch].cfg_valid);
}

void dib_shw_escap(unsigned ch){
	console_printf(" es_cap:%02Xh", dib_cfg[ch].estop_cap);
}

void dib_shw_lkcap(unsigned ch){
	console_printf(" lk_cap:%02Xh", dib_cfg[ch].lock_cap);
}

void dib_shw_rcap1(unsigned ch){
	console_printf(" rcap1:%02Xh", dib_cfg[ch].resv_1);
}

void dib_shw_rcap2(unsigned ch){
	console_printf(" rcap2:%02Xh", dib_cfg[ch].resv_2);
}

void dib_shw_rcap3(unsigned ch){
	console_printf(" rcap3:%02Xh", dib_cfg[ch].resv_3);
}

void dib_shw_rcap4(unsigned ch){
	console_printf(" rcap4:%02Xh", dib_cfg[ch].resv_4);
}

/*
|---------------------------------------------------------------
|   DIB_SET_ENB() - set DIB Enable Status
|
|   Set DIB status flags to reflect updated DIB Enables
|   for each of the ports.    These values are returned
|   by the CAN ACT Cmd: ACT_SET_ENB.
|   Note: that these values will also be returned in
|   the DB1 CAN status messages, but that takes too long
|   for a response to the UCC.
|---------------------------------------------------------------
*/
void dib_set_enb(unsigned short enb)
{
	int i;
	unsigned short mask;
	BYTE old_stat;

    if(svr_verbose >= 3){
        log_printf ("New tds_lock_enb %04Xh", enb);
    }

    mask = 0x0001;
    for(i=0;i<16;i++){
    	old_stat = dib_stat[i].lk_stat;
    	if(enb & mask)
    		dib_stat[i].lk_stat |= DIB_REM_ENB;
    	else
    		dib_stat[i].lk_stat &= ~DIB_REM_ENB;
    	if(old_stat != dib_stat[i].lk_stat){
    		// Show log of changes..
    		if(can_verbose >= 2) {
                log_newline();
                dib_shw_ch(i);
                dib_shw_lk(i);
            }
    	}
    	mask <<= 1;
    }

}


