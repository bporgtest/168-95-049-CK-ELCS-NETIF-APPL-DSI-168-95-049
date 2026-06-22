/*
|====================================================================================
|
|   DevSvr.C  - Device TCP/IP Server Application
|
|   Functions to implement a TCP/IP server for communicating device
|   data to a remote client.
|
|   The LWIP driver stack is utilized here.
|
|   SvrSendRsp() - format and send response message
|   SvrUpdate() - Check for and handle Server call backs
|
|   Server can be compiled for either TCP or UDP sockets.
|   See USE_UDP flag.
|
|   ** TCP functions **
|   TcpSvrReceive() - TCP Recieve data call back function
|   TcpSvrError() - TCP Error Callback function
|   TcpSvrPoll() - TCP polling callback function
|   TcpSvrSent() - TCP Sent Data Call Back Function
|   TcpSvrAccept() - TCP ACCEPT call back function
|   TcpSvrHandler() - TCP Periodic Callback function
|
|   ** UDP functions **
|

|   Svr_Init() - Server initialization
|   CalcCcittCrc16() - CRC-16 Calc
|   SvrCmdRsp() -  Send Response to TDS after CMD executes
|
|====================================================================================
*/
#include <string.h>
#include "utils/lwiplib.h"

#include "inc/hw_types.h"
#include "NetIF.H"
#include "Dib.H"
#include "NVCfg.h"
#include "CanTask.h"
#include "ConsoleTask.h"
#include "inc/hw_memmap.h"
#include "inc/hw_ethernet.h"
#include "driverlib/gpio.h"
#include "driverlib/ethernet.h"

#define DEVSVR_C
#include "DevSvr.h"
#undef  DEVSVR_C





// Local Values

// Hold Server data here
// Note: to support additional clients, add additional instances (or use an array)
    tSvrData g_SvrData;   // Hold data here..


// RX parameters - used with RX callback function
unsigned volatile svr_rx_flag;     // 1 = recv func called
unsigned volatile svr_busy_flag;   // 1 = Cmd RX'd, TX is pending...
unsigned volatile svr_rx_overrun_cnt;   // count # of times RX received before ready
unsigned volatile svr_tx_busy_flag;  // 1 = TX is started
unsigned volatile svr_tx_err_cnt;    // cnt # of TX errors
unsigned volatile svr_int_st;        // image of Interrupt Status Reg

void *svr_rx_arg;   // ptr to SVR data structure from RX function
struct pbuf *svr_rx_pbuf;  // ptr to pdata structure (RX Data) from RX function
err_t svr_rx_err;    // RX function error code (only used with TCP)
#if USE_UDP
struct udp_pcb *svr_rx_pcb;   // ptr to UDP control block
u16_t volatile svr_rx_port;   // RX PORT num of remote client
struct ip_addr svr_rx_ip_addr;  // RX IP num of remote client (this message)
struct ip_addr svr_remote_ip_addr;  // IP of remote client (when first connected)
unsigned volatile svr_poll_flag;    // 1 = svr_poll called

#else   // TCP
struct tcp_pcb *svr_rx_pcb;    // TCP Control Block of RX func
unsigned volatile tcp_close_flag;  // 1=RX'd Null buffer - close connection
#endif


#if USE_TCP
//  tcp_err parameters - use with TCP Error Callback function
unsigned volatile tcp_err_flag;    // 1 = tcp_err called
err_t  volatile tcp_err_code;      // error from tcp_err func
void  *tcp_err_arg;

//  tcp_poll parameters - use with TCP Polling callback function
unsigned volatile tcp_poll_flag;    // 1 = tcp_poll called
struct tcp_pcb *tcp_poll_pcb;
void *tcp_poll_arg;

//  tcp_sent parameters - use with TCP data sent callback function
unsigned volatile tcp_sent_flag;    // 1 = tcp_sent called
unsigned volatile tcp_sent_cnt;     // inc each sent event
struct tcp_pcb *tcp_sent_pcb;
void *tcp_sent_arg;
u16_t tcp_sent_len;

// tcp_accept parameters - use with TCP Accept Callback function
unsigned volatile tcp_accept_flag;
void *tcp_accept_arg;
struct tcp_pcb *tcp_accept_pcb;
err_t tcp_accept_err;
#endif // TCP


//
// External Globals
//




/*
|-------------------------------------------------------------------------
|   SvrSendRsp() - format and send response message
|
|   This routine is called to format and send a response back to
|   the client, after first processing a received command.
|-------------------------------------------------------------------------*/
#if USE_UDP
void SvrSendRsp(struct udp_pcb *pcb, unsigned short mid_rsp, unsigned char sel)
#else   // TCP
void SvrSendRsp(struct tcp_pcb *pcb, unsigned short mid_rsp, unsigned char sel)
#endif
{
    unsigned char ucbuf[256];       // TX Buffer - assemble data here
    tMsgHdr *pMsgHdr;               // ptr to message header struc
    tGetStatus *pGetStatus;         // ptr to Get Status report
    tGetVersion *pGetVersion;       // ptr to Get Version report
    tGetDevProp *pGetDevProp;       // ptr to Get Device Properies report
    tELCCTime *pGetTime;            // ptr to Get Time report
    tGetPortCfg *pGetPortCfg;       // ptr to Get Port Config report
    int i, n;
    err_t err;
#if USE_UDP
    struct pbuf *tx_pbuf;           // ptr to pbuf holding TX data
    tSvrData *pSvrData;       // local ptr to server data structure

    pSvrData = &g_SvrData;    // find our global SvrData
#endif

//    if(svr_verbose >= 2)
//      log_printf ("SvrSendRsp: ");

    // Pack header
    pMsgHdr = (tMsgHdr *)ucbuf;
    pMsgHdr->msg_sync_pat = MSG_SYNC_DAT;
    pMsgHdr->msg_crc = 0;  // zero for now..
    pMsgHdr->msg_did = TDS_ID;
    pMsgHdr->msg_sid = ELCC_ID;
    pMsgHdr->msg_tid1 = tds_tid1;    // echo from RX
    pMsgHdr->msg_tid2 = tds_tid2;    // echo from RX
    pMsgHdr->msg_mid = mid_rsp;
    pMsgHdr->msg_len = 0;  // start with default no message body

    // Pack selected body data
    switch(mid_rsp){
        case PING_RSP:
        case REBOOT_RSP:
            // No data
            break;

        case GETSTAT_RSP:
        case SETMODE_RSP:
        case CLRFLTS_RSP:
        case SETDOUT_RSP:
        case PLSDOUT_RSP:
        case SETENB_RSP:
        case SETSWILCK_RSP:
            // All of these commands return the same ELCC Status data
            // Return current Sensor status
            pGetStatus = (tGetStatus *)(ucbuf+MSG_HDR_LEN);
            pGetStatus->sys_estop = (ec1_stat.sys_flags & SYS_ESTOP) ? 1:0;  // 0: system E-Stop State (0=Clear-Run, 1=Set-Stop)
            pGetStatus->sys_ilock = (ec1_stat.sys_flags & SYS_LOCK) ? 1:0;   // 1: system interlock state (0=Clear-Run, 1=Set-Stop)
            pGetStatus->elcc_state = ec1_stat.sys_state;        // 2: ELCC Operational State
            pGetStatus->cfg_valid = (ec1_stat.sys_flags & CFG_VALID) ? 1:0;  // 3: 1=ELCC Configuration is valid
            pGetStatus->local_mode = (ec1_stat.sys_flags & LOCAL_MODE) ? 1:0;  // 4: 1=Local Front Panel Mode, 0=Remote TDS mode
            pGetStatus->elcc_fault = ec1_stat.sys_fault;        // 5: ELCC Fault Code (0=none)
            pGetStatus->elcc_fault_ext = ec1_stat.fault_val;   // 6,7: Extended Fault code
            pGetStatus->sw_ilock = (ec1_stat.tds_lock == TDSLOCK_ON) ? 1:0;          // 8: Software Ilock state (0=Clear-Run, 1=Set-Stop)
            pGetStatus->ready_state = ec1_stat.sys_ready;       // 9: Readiness state
            pGetStatus->rsv1 = 0;              // 10-11: Reserved WORD 1
            pGetStatus->rsv2 = 0;              // 12-13: Reserved WORD 2
            pGetStatus->rsv3 = 0;              // 14-15: Reserved WORD 3
            for(i=0; i<NUM_DIB_CH; i++){
                pGetStatus->pstat[i].state = (dib_stat[i].devst & 0x0F);        // 0: Port State code
                if(dib_stat[i].ready)
                    pGetStatus->pstat[i].state |= 0x80;     // Port is Ready
#if USE_CFG_VALID
                if(dib_stat[i].cfg_valid)
                	pGetStatus->pstat[i].state |= 0x40;     // CFG_VALID
#endif
                pGetStatus->pstat[i].fault = dib_stat[i].fault;        // 1: Port Fault code
                pGetStatus->pstat[i].estop = dib_stat[i].es_stat;      // 2: Port Estop status
                pGetStatus->pstat[i].ilock = dib_stat[i].lk_stat;      // 3: Port ilock status
                pGetStatus->pstat[i].dio = dib_stat[i].dio_stat;       // 4: Digital I/O status
                pGetStatus->pstat[i].cflg = (dib_stat[i].change_flags & 0x07);  // 5: Change Flags
                dib_stat[i].change_flags &= ~DIB_CHG_STAT;  // clear status change flag
                pGetStatus->pstat[i].s1 = dib_stat[i].aux1;      // 6: AUX bytes
                pGetStatus->pstat[i].s2 = dib_stat[i].aux2;      // 7: AUX bytes
            }
            pMsgHdr->msg_len = sizeof(tGetStatus);
//            GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, 0);  // PB1 low
            break;


        case GETVERS_RSP:
            // Return Requested Version
            // Version data must be prefilled before entry here.
            pGetVersion = (tGetVersion *)(ucbuf+MSG_HDR_LEN);
            switch(sel){
                case 0:   // ELCC Main App
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = ec_vers.minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = ec_vers.major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = ec_vers.day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = ec_vers.month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = ec_vers.year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = 0;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = ec_vers.serno;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
                case 1:  // ELCC Bootloader
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = ec_boot_vers.minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = ec_boot_vers.major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = ec_boot_vers.day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = ec_boot_vers.month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = ec_boot_vers.year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = 0;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = ec_boot_vers.serno;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
                case 2:  // Network App
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = Version_Minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = Version_Major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = Version_Day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = Version_Month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = Version_Year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = Version_Cfg;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = nv_serno;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
                case 3:  // Network Bootloader
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = boot_vers.minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = boot_vers.major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = boot_vers.day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = boot_vers.month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = boot_vers.year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = boot_vers.cfg;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = 0;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
                case 4:  // Front Panel App
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = fp_vers.minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = fp_vers.major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = fp_vers.day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = fp_vers.month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = fp_vers.year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = 0;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = fp_vers.serno;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
                case 5:  // Front Panel Bootloader
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = fp_boot_vers.minor;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = fp_boot_vers.major;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = fp_boot_vers.day;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = fp_boot_vers.month;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = fp_boot_vers.year;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = 0;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = fp_boot_vers.serno;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;

                default:  // unknown
                    pGetVersion->Entity = sel;       // 0: Software entity: 0-5
                    pGetVersion->VerMinor = 0;     // 1: Software Version Minor 0..99
                    pGetVersion->VerMajor = 0;     // 2: Software Version Major 0..9
                    pGetVersion->VerDay = 0;       // 3: Version Day of Month, 0..31
                    pGetVersion->VerMonth = 0;     // 4: Version Month of Year, 1..12
                    pGetVersion->VerYear = 0;      // 5: Version Year after 2000 (0..99)
                    pGetVersion->BoardRev = 0;     // 6: Board Revision code
                    pGetVersion->SB1 = 0;          // 7: spare
                    pGetVersion->Serial = 0;      // 8-9: Serial Number 0..65535
                    pGetVersion->SW2 = 0;         // 10-11: reserved
                    break;
            }
            pMsgHdr->msg_len = sizeof(tGetVersion);
            break;


        case GETDEVINFO_RSP:
            // Return Requested Device Properties
            // pass sel = ch number (1-16)
            pGetDevProp = (tGetDevProp *)(ucbuf+MSG_HDR_LEN);
            sel--;  // 1-16 => 0-15
            if(sel > 15)
                sel = 0;
            pGetDevProp->port = sel+1;      // 0: Port # 1-16
            pGetDevProp->s1 = 0;            // 1: spare byte
            pGetDevProp->serno = dib_vers[sel].serno;     // 2-3: device serial number
            pGetDevProp->id = dib_cfg[sel].id;            // 4-5: device ID
            pGetDevProp->escap = dib_cfg[sel].estop_cap;         // 6: Estop Capabilities
            pGetDevProp->lkcap = dib_cfg[sel].lock_cap;      // 7: Lock Capabilities
            pGetDevProp->r1 = dib_cfg[sel].resv_1;           // 8: reserved cap
            pGetDevProp->r2 = dib_cfg[sel].resv_2;           // 9: reserved cap
            pGetDevProp->r3 = dib_cfg[sel].resv_3;           // 10: reserved cap
            pGetDevProp->r4 = dib_cfg[sel].resv_4;           // 11: reserved cap
            pGetDevProp->ver_minor = dib_vers[sel].minor;    // 12: Version Minor
            pGetDevProp->ver_major = dib_vers[sel].major;    // 13: Version Major
            pGetDevProp->ver_day = dib_vers[sel].day;        // 14: Version day
            pGetDevProp->ver_mon = dib_vers[sel].month;      // 15: Version month
            pGetDevProp->ver_year = dib_vers[sel].year;      // 16: Version year
            pGetDevProp->ver_hwcfg = dib_vers[sel].hwcfg;    // 17: Version HWCFG + Protocol
            pGetDevProp->s2 = 0;     // 18: spare pad
            pGetDevProp->s3 = 0;     // 19: spare pad
            for(i=0; i<20; i++){
                pGetDevProp->name[i] = dib_cfg[sel].name[i];  // 20-39: Device Name (ASCII)
            }
            dib_stat[i].change_flags &= ~DIB_CHG_PROP;  // clear device Property change flag
            pMsgHdr->msg_len = sizeof(tGetDevProp);
            break;

        case GETTIME_RSP:
        case SETTIME_RSP:
            // Return current ELCC Time of Day
            pGetTime = (tELCCTime *)(ucbuf+MSG_HDR_LEN);
            *pGetTime = elcc_time;
            pMsgHdr->msg_len = sizeof(tELCCTime);
            break;

        case GETCFG_RSP:
        case SETCFG_RSP:
            // Return the ELCC port config from NV
            pGetPortCfg = (tGetPortCfg *)(ucbuf+MSG_HDR_LEN);
            for(i=0; i<16; i++){
                pGetPortCfg->pcfg[i].id = dib_port_cfg[i].cfg_id;
                pGetPortCfg->pcfg[i].escap = dib_port_cfg[i].cfg_escap;
                pGetPortCfg->pcfg[i].lkcap = dib_port_cfg[i].cfg_lkcap;
                pGetPortCfg->pcfg[i].s1 = dib_port_cfg[i].cfg_rsv1;
                pGetPortCfg->pcfg[i].s2 = dib_port_cfg[i].cfg_rsv2;
                dib_stat[i].change_flags &= ~DIB_CHG_CFG;  // clear port config change flag
            }
            pMsgHdr->msg_len = sizeof(tGetPortCfg);
            break;

        case GETDEVCFG_RSP:
            // Return the actual Device capabilites
            pGetPortCfg = (tGetPortCfg *)(ucbuf+MSG_HDR_LEN);
            for(i=0; i<16; i++){
                pGetPortCfg->pcfg[i].id = dib_cfg[i].id;
                pGetPortCfg->pcfg[i].escap = dib_cfg[i].estop_cap;
                pGetPortCfg->pcfg[i].lkcap = dib_cfg[i].lock_cap;
                pGetPortCfg->pcfg[i].s1 = dib_cfg[i].resv_1+(dib_cfg[i].resv_2<<8);
                pGetPortCfg->pcfg[i].s2 = dib_cfg[i].resv_3+(dib_cfg[i].resv_4<<8);
            }
            pMsgHdr->msg_len = sizeof(tGetPortCfg);
            break;

        default:  // unknown - do nothing
        	log_printf("SvrSendRsp *** Bad RspID: %u", mid_rsp);
            return;  // exit without sending..
            break;
    }

    // Set header crc
    pMsgHdr->msg_crc = CalcCcittCrc16 ((pMsgHdr->msg_len-4) + MSG_HDR_LEN, 4, ucbuf);

    if(svr_verbose >= 4){
        log_printf ("TxMsg> Sync:%04Xh crc:%04Xh did:%d sid:%d tid:%04X:%04Xh mid:%d len:%d ",
            pMsgHdr->msg_sync_pat,
            pMsgHdr->msg_crc,
            pMsgHdr->msg_did,
            pMsgHdr->msg_sid,
            pMsgHdr->msg_tid1,
            pMsgHdr->msg_tid2,
            pMsgHdr->msg_mid,
            pMsgHdr->msg_len
            );

        switch(mid_rsp){
            case PING_RSP:
                console_printf("\n-PING");
                break;
            case GETSTAT_RSP:
            	console_printf("\n-GETSTAT");
                break;
            case GETVERS_RSP:
            	console_printf("\n-GETVERS");
                break;
            case REBOOT_RSP:
            	console_printf("\n-REBOOT");
                break;
            case SETMODE_RSP:
            	console_printf("\n-SETMODE");
                break;
            case CLRFLTS_RSP:
            	console_printf("\n-CLRFAULT");
                break;
            case SETDOUT_RSP:
            	console_printf("\n-SETDOUT");
                break;
            case PLSDOUT_RSP:
            	console_printf("\n-PLSDOUT");
                break;
            case GETDEVINFO_RSP:
            	console_printf("\n-GETDEVINFO");
                break;
            case SETENB_RSP:
            	console_printf("\n-SETENB");
                break;
            case GETTIME_RSP:
            	console_printf("\n-GETTIME");
                break;
            case SETTIME_RSP:
            	console_printf("\n-SETTIME");
                break;
            case GETCFG_RSP:
            	console_printf("\n-GETCFG");
                break;
            case SETCFG_RSP:
            	console_printf("\n-SETCFG");
                break;
            case GETDEVCFG_RSP:
            	console_printf("\n-GETDEVCFG");
                break;
            case SETSWILCK_RSP:
            	console_printf("\n-SETSWILCK");
                break;
            default:  // unknown - do nothing
            	console_printf("\n-UNKNOWN");
                break;
        }
        if(svr_verbose >= 5) {
        	if(pMsgHdr->msg_len > MSG_HDR_LEN) {
        		console_printf ("\ndata:");
        		n = MSG_HDR_LEN;
        		for(i=0; i<pMsgHdr->msg_len; i++)
        			console_printf ("%02X.", ucbuf[n++]);
        	}
        	console_printf ("\n");
        }
    }
    else if(svr_verbose >= 3){
        log_printf ("TxMsg> mid:%d tid:%u",
        		mid_rsp, tds_tid1);
    }


    // Clear BUSY flag, which allows a new RX msg to be accepted.
    // This is cleared just before sending, to ensure
    // it is cleared before client gets response.
    svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX

    // Send Response
#if USE_UDP

    // Allocate a pbuf to hold TX data
	tx_pbuf = pbuf_alloc(PBUF_TRANSPORT, pMsgHdr->msg_len+MSG_HDR_LEN, PBUF_RAM);
	if(tx_pbuf == NULL){
        log_printf("SvrSendRsp - Fault: No TX buffer space!");
	}
	else {
		// copy data to send
		memcpy(tx_pbuf->payload, ucbuf, pMsgHdr->msg_len+MSG_HDR_LEN);

		// send data (any error results in message lost..)
		GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, GPIO_PIN_1);  // PB1 High
		svr_tx_busy_flag = 1;
		err = udp_send(pcb, tx_pbuf);
//		GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, 0);  // PB1 low
		if(err != ERR_OK){
			log_printf("upd_send error:%d mid:%d tid:%u", err, mid_rsp, tds_tid1);
		}

		// release pbuf
		// Note: if pbuf was queued in send(), then ref cnt was increased and
		//       it won't be freed here, but later when actually sent.
		pbuf_free(tx_pbuf);

        //
        // Reset the connection timeout.
        //
        pSvrData->ulConnectionTimeout = 0;

		GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2, 0);  // PB2 low
	}
#else
    if(tcp_sndbuf(pcb) >= pMsgHdr->msg_len+MSG_HDR_LEN) {
        tcp_write(pcb, ucbuf, pMsgHdr->msg_len+MSG_HDR_LEN, 1);
        tcp_output(pcb);   // make it go..
        GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2, 0);  // PB2 low
    }
    else {      // else no buffer space - drop response
        log_printf("SvrSendRsp - Fault: No TX buffer space!");
    }
#endif

}   // SvrSendRsp()



/*
|-------------------------------------------------------------------------
|   SvrUpdate() - Check for and handle Server call backs
|
|   This function is called every pass through the main loop
|   to process TCP or UDP actions from callbacks:
|
|   TCP Callbacks
|     TCP_RECEIVE - data has been received
|     TCP_SENT - data has been sent
|     TCP_ERROR - error has occurred
|     TCP_ACCEPT - accept client connection
|     TCP_POLL  - periodic polling
|
|   UDP callbacks:
|     UdpSvrReceive - data has been received

|
|   These TCP Callback functions occur under the LWIP context,
|   which is actually the Ethernet Hardware interrupt thread.
|   Since these are essentially interrupt functions, they cannot
|   use functions such as printf which is also used by the main
|   loop thread.  Therefore this function is used to handle as
|   much of the processing as possible within in the main thread.
|   This allows the PRINTFs to work.
|
|   Some tasks, such as the Accept function, still require
|   processing within the call back function, due to the
|   required return status code.
|
|   Each of the callback functions has a set of arguments, which
|   are passed here in static globals.
|-------------------------------------------------------------------------
*/
void SvrUpdate(void)
{
	tSvrData *pSvrData;       // local ptr to server data structure
    tMsgHdr *pMsgHdr;         // ptr to message header struc
    tSetCmdArg *pSetCmdArg;   // ptr to command arg struc (4 bytes)
    tDIB_PORT_CFG_REC *pSetPortCfg;   // ptr to SetPort data struc
    unsigned char *ucBuf;     // ptr to rx data
    unsigned short calc_crc;   // calc'd CRC for RX msg
    int i, n;
    unsigned mask;
    unsigned char btemp;
    tELCCTime orig_time;
    static unsigned old_ovr_cnt;
#if USE_TCP
    unsigned abort_connection;
#endif
    static unsigned old_txerr_cnt;
//    static unsigned old_int_st;


#if USE_TCP
    abort_connection = 0;
    //*************************************************************
    //
    //  Handle TCP_ACCEPT callback
    //
    //  Here we simply print messages triggered by actions in the
    //  tcp_accept() function,as that task must handle the important
    //  functions.
    //
    //   tcp_accept_arg    is a ptr to our SvrData data for this connection.
    //   tcp_accept_pcb    is the pointer to the TCP control structure.
    //
    //*************************************************************
    if(tcp_accept_flag != 0){

        //  Here we simply print status messages
        //    according to what happened.

        if(svr_verbose >= 1) {
            //    *** Note: add printout of remote IP and Port ***
            //        pcb->remote_ip
            //        pcb->remote_port

            if(tcp_accept_flag == 1) {
                log_printf ("TcpAccept SvrState: CONNECTED");
            }
            else if(tcp_accept_flag == 2){
                log_printf ("TcpAccept SvrState: REFUSED");
            }
            else {   // shouldn't get here?
                log_printf ("TcpAccept?");
            }
        }
        tcp_accept_flag = 0;
    }  // tcp_accept

    //*************************************************************
    //
    //  Handle TCP_ERR callback
    //
    //    tcp_err_arg     is a pointer to the SvrData struc
    //    tcp_err_code    is the error that was detected
    //
    //   Some errors:
    //  #define ERR_ABRT       -4     Connection aborted.
    //  #define ERR_RST        -5     Connection reset.
    //  #define ERR_CLSD       -6     Connection closed.
    //  #define ERR_CONN       -7     Not connected.
    //*************************************************************
    if(tcp_err_flag){
        if(svr_verbose >= 1)
            log_printf ("TcpSvrError: %d", tcp_err_code);

        pSvrData = tcp_err_arg;

        //
        // Increment our error counter.
        //
        pSvrData->ucErrorCount++;
        pSvrData->eLastErr = tcp_err_code;

        // does LwIP close the connection before
        // getting here?
        // Do we need to somehow close() and abort()?



        //
        // Reinitialize the server state to wait for incoming connections.
        //
        pSvrData->pConnectPCB = NULL;
        if(pSvrData->eSvrState != STATE_SVR_LISTEN){
            pSvrData->eSvrState = STATE_SVR_LISTEN;
            if(svr_verbose >= 1)
                log_printf ("TcpSvrError SvrState: LISTEN");
            pSvrData->ulConnectionTimeout = 0;
        }

		// Make sure BUSY flag is clear to allow new RX
		svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX
		tcp_sent_cnt = 0;

        tcp_err_flag = 0;
    }  // end tcp_err_flag


    //*************************************************************
    // If a null packet is Received by the RX function,
    //   close the connection.
    //*************************************************************
    if(tcp_close_flag){
		if(svr_verbose >= 1)
			log_printf ("TCP Close");

		pSvrData = svr_rx_arg;

		//
		// Clear out all of the TCP callbacks.
		//
		tcp_arg(svr_rx_pcb, NULL);
		tcp_sent(svr_rx_pcb, NULL);
		tcp_recv(svr_rx_pcb, NULL);
		tcp_err(svr_rx_pcb, NULL);
		tcp_poll(svr_rx_pcb, NULL, 1);

		//
		// Close the TCP connection.
		//
		tcp_close(svr_rx_pcb);

		//
		// Clear out the session PCB.
		//
		pSvrData->pConnectPCB = NULL;

		// Make sure BUSY flag is clear to allow new RX
		svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX
		tcp_sent_cnt = 0;

		//
		// Revert to listening state.
		//
		pSvrData->eSvrState = STATE_SVR_LISTEN;
		if(svr_verbose >= 1)
			log_printf ("TcpSvrClose SvrState: LISTEN");

		tcp_close_flag = 0;
    }

    //*************************************************************
    //
    //  Handle TCP_SENT call back
    //
    //
    //   tcp_sent_arg    is a pointer to the SvrData struc
    //   tcp_sent_pcb    is a pointer to the TCP control structure.
    //   tcp_sent_len    is the length of the data transmitted
    //
    //*************************************************************
    if(tcp_sent_flag){

        if(svr_verbose >= 4)
            log_printf ("TcpSvrSent: %u cnt:%u", tcp_sent_len, tcp_sent_cnt);
        else if(svr_verbose >= 3){
            console_printf (" [S:%u]", tcp_sent_cnt);
        }

        pSvrData = tcp_sent_arg;

        //
        // Reset the connection timeout.
        //
        pSvrData->ulConnectionTimeout = 0;

        tcp_sent_flag = 0;
    }  // end tcp_sent
#endif  // TCP

    //*************************************************************
    // Handle TCP or UDP RECEIVE call back function
    // Any RX data ready to process?
    //*************************************************************
    if(svr_rx_flag) {
        svr_rx_flag = 0;

        if(svr_verbose >= 4)
            log_printf ("SvrReceive: ");

        pSvrData = svr_rx_arg;

        //
        //  Process Received Data
        //
        if((svr_rx_err == ERR_OK) && (svr_rx_pbuf != NULL))
        {
            if(svr_verbose >= 4)
            	console_printf (" len: %d tot_len:%d", svr_rx_pbuf->len, svr_rx_pbuf->tot_len);

            // Process received data
            // Note: in all events, the data is consumed and pbuf released
            //       then end of this block.
            //

            // p is ptr to pbuf structure holding received data.
            //
            // While several pbuf's can be chained, we assume here that
            // a complete message arrives in one pbuf.   Otherwise
            // ignore extra blocks.


            // Check if at least the minimum header size was received
            if(svr_rx_pbuf->len >= MSG_HDR_LEN){
                pMsgHdr = (tMsgHdr *)(svr_rx_pbuf->payload);   // ptr to RX data
                // check header integrity
                if(svr_verbose >= 4){
                    log_printf ("RxMsg> Sync:%04Xh crc:%04Xh did:%d sid:%d tid:%04X:%04Xh mid:%d len:%d ",
                        pMsgHdr->msg_sync_pat,
                        pMsgHdr->msg_crc,
                        pMsgHdr->msg_did,
                        pMsgHdr->msg_sid,
                        pMsgHdr->msg_tid1,
                        pMsgHdr->msg_tid2,
                        pMsgHdr->msg_mid,
                        pMsgHdr->msg_len);
                }
                else if(svr_verbose >= 3){
                    log_printf ("RxMsg> mid:%d tid:%u",
                        pMsgHdr->msg_mid, pMsgHdr->msg_tid1);
                }

                // Check Header Values..
                if(pMsgHdr->msg_sync_pat != MSG_SYNC_DAT){
                    if(svr_verbose >= 2)
                    	console_printf ("\nBad SYNC: %04Xh should be %04Xh", pMsgHdr->msg_sync_pat, MSG_SYNC_DAT);
                }
                else if(pMsgHdr->msg_did != ELCC_ID){
                    if(svr_verbose >= 2)
                    	console_printf ("\nBad DID: %d should be %d", pMsgHdr->msg_did, ELCC_ID);
                }
                else if(svr_rx_pbuf->len < (MSG_HDR_LEN+pMsgHdr->msg_len)){
                    if(svr_verbose >= 2)
                    	console_printf ("\nBuffer too short: %d should be %d", svr_rx_pbuf->len, MSG_SYNC_DAT, (MSG_HDR_LEN+pMsgHdr->msg_len));
                }
                else {
                    // Header checks are OK

                    // save TID values to echo back in response
                    tds_tid1 = pMsgHdr->msg_tid1;
                    tds_tid2 = pMsgHdr->msg_tid2;




                    ucBuf = svr_rx_pbuf->payload;   // ptr to data buf (bytes)
                    calc_crc = CalcCcittCrc16 ((pMsgHdr->msg_len-4) + MSG_HDR_LEN, 4, ucBuf);
                    if(calc_crc != pMsgHdr->msg_crc){
                        if(svr_verbose >= 2)
                        	console_printf ("\nBad CRC: %04Xh should be %04Xh",
                                pMsgHdr->msg_crc,
                                calc_crc
                                );
                    }
                    else {  // OK to process command

                    	pSetCmdArg = (tSetCmdArg *)(ucBuf+MSG_HDR_LEN);   // ptr to RX data

                        if(svr_verbose >= 5) {
                            if(pMsgHdr->msg_len > 0) {
                            	console_printf ("\nrxdata:");
                                n = MSG_HDR_LEN;
                                for(i=0; i<pMsgHdr->msg_len; i++)
                                	console_printf ("%02X.", ucBuf[n++]);
                            }
                        }

                        // If this is first message from Client, then complete "Connection".
                        if(pSvrData->eSvrState == STATE_SVR_LISTEN){
                        	pSvrData->eSvrState = STATE_SVR_CONNECTED;
                            if(svr_verbose >= 1)
                                log_printf ("SvrRx SvrState: CONNECTED");
                            pSvrData->ulConnectionTimeout = 0;  // start timeout timer

                            // Remember the IP of the remote client
                            svr_remote_ip_addr.addr = svr_rx_ip_addr.addr;

                            // Connect to senders IP
                            udp_connect(svr_rx_pcb, &svr_rx_ip_addr, TDS_PORT);

                            if(svr_verbose >= 2) {
                            	log_printf("Remote IP: ");
                                DisplayIPAddress(svr_rx_ip_addr.addr);
                                console_printf(":%u", svr_rx_port);
                            }
                        }
                        //
                        //  else check that remove IP is same as we originally connected with...
                        //
                        else {
                        	if(svr_remote_ip_addr.addr != svr_rx_ip_addr.addr){
                                if(svr_verbose >= 2) {
                                	log_printf("Unexpected Remote IP: ");
                                    DisplayIPAddress(svr_rx_ip_addr.addr);
                                    console_printf(":%u", svr_rx_port);
                                }
                                // force cmd to be skipped below with no response
                                pMsgHdr->msg_mid = NULL_MID;
                        	}
                        }


                         // Process commands
                         // - Some commands have immediate response, while
                         // - other require a delayed response after sending
                         //  - data to the EC via the CAN bus..
                         switch(pMsgHdr->msg_mid){
                             case PING_MID:
                                 SvrSendRsp(svr_rx_pcb, PING_RSP, 0);
                                 break;

                             case GETSTAT_MID:
                                 SvrSendRsp(svr_rx_pcb, GETSTAT_RSP, 0);
                                 break;

                             case GETVERS_MID:

                                 switch(pSetCmdArg->cmd[0]){
                                     case 2:  // NC App
                                    	 if(svr_verbose >= 1){
                                    		 log_newline();
                                    		 show_nc_vers();
                                    		 show_nc_serno();
                                    	 }
                                         SvrSendRsp(svr_rx_pcb, GETVERS_RSP, pSetCmdArg->cmd[0]);
										 break;

                                     case 3:  // NC boot
                                    	 if(svr_verbose >= 1){
                                    		 log_newline();
                                    		 show_nc_boot_vers();
                                    	 }
                                         SvrSendRsp(svr_rx_pcb, GETVERS_RSP, pSetCmdArg->cmd[0]);
                                         break;

                                     default:
                                         // All others need CAN bus action

                                         // Save Cmd for later execution
                                         TdsCmd.cmd = GETVERS_MID;
                                         TdsCmd.rsp = GETVERS_RSP;
                                         TdsCmd.arg = *pSetCmdArg;
                                         break;
                                 }
                                 break;

                             case REBOOT_MID:
                                 // Ack cmd immediately
                                 SvrSendRsp(svr_rx_pcb, REBOOT_RSP, 0);

                                 if(ec1_stat.sys_state < SYS_RUN_ST){  // only supported in Setup states

#if USE_TCP
                                	 // close socket
                                     tcp_close(svr_rx_pcb);
#else // USE_UDP
                                     // unhook PCB - probably not needed, since nothing is actually sent to client
                                     udp_disconnect(svr_rx_pcb);   // disconnect remote IP
                                     udp_remove(svr_rx_pcb);       // remove PCB from UDP RX list
#endif
                                     // Save Cmd for later execution
                                     TdsCmd.cmd = REBOOT_MID;
                                     TdsCmd.rsp = REBOOT_RSP;
                                     TdsCmd.arg = *pSetCmdArg;
                                 }
                                 break;

                             case SETMODE_MID:
                                 // Save Cmd for later execution
                                 TdsCmd.cmd = SETMODE_MID;
                                 TdsCmd.rsp = SETMODE_RSP;
                                 TdsCmd.arg = *pSetCmdArg;
                                 break;

                             case CLRFLTS_MID:
                                 // Save Cmd for later execution
                                 TdsCmd.cmd = CLRFLTS_MID;
                                 TdsCmd.rsp = CLRFLTS_RSP;
                                 TdsCmd.arg = *pSetCmdArg;
                                 break;

                             case SETDOUT_MID:
                                 // Save Cmd for later execution
                                 TdsCmd.cmd = SETDOUT_MID;
                                 TdsCmd.rsp = SETDOUT_RSP;
                                 TdsCmd.arg = *pSetCmdArg;
                                 if(svr_verbose >= 2){
                                	 log_printf ("SetDout(%d) out%d=%d ", pSetCmdArg->cmd[0], pSetCmdArg->cmd[1], pSetCmdArg->cmd[2]);
                                 }
                                 break;

                             case PLSDOUT_MID:
                                 // Save Cmd for later execution
                                 TdsCmd.cmd = PLSDOUT_MID;
                                 TdsCmd.rsp = PLSDOUT_RSP;
                                 TdsCmd.arg = *pSetCmdArg;
                                 if(svr_verbose >= 2){
                                     log_printf ("\nPulseDout(%d) out%d=%d ", pSetCmdArg->cmd[0], pSetCmdArg->cmd[1], pSetCmdArg->cmd[2]);
                                 }
                                 break;

                             case GETDEVINFO_MID:
                                 pSetCmdArg = (tSetCmdArg *)(ucBuf+MSG_HDR_LEN);   // ptr to RX data
                                 SvrSendRsp(svr_rx_pcb, GETDEVINFO_RSP, pSetCmdArg->cmd[0]);
                                 break;

                             case SETENB_MID:
                                 // pack enables into bit masked word
                                 mask = 0x0001;
                                 n = MSG_HDR_LEN;  // start of data block
                                 tds_lock_enb = 0;
                                 for(i=0;i<16;i++){
                                     if(ucBuf[n++])
                                         tds_lock_enb |= mask;
                                     mask <<= 1;
                                 }
                                 if(svr_verbose >= 2){
                                     log_printf ("tds_lock_enb %04Xh", tds_lock_enb);
                                 }
                                 // Save Cmd for later execution
                                 TdsCmd.cmd = SETENB_MID;
                                 TdsCmd.rsp = SETENB_RSP;
                                 break;

                             case GETTIME_MID:
                                 SvrSendRsp(svr_rx_pcb, GETTIME_RSP, 0);
                                 break;

                             case SETTIME_MID:
                                 // if(ec1_stat.sys_state < SYS_RUN_ST){  // only supported in Setup states
                                     // Set new Time
                            	     orig_time = elcc_time;
                                     elcc_time = *(tELCCTime *)(ucBuf+MSG_HDR_LEN);
                                     if(svr_verbose >= 2){
                                    	 log_printf("SetTime Delta: %d Secs", elcc_time-orig_time);
                                    	 shw_time_of_day();
                                     }
                                 // }
                                 // else return unchanged time
                                 SvrSendRsp(svr_rx_pcb, SETTIME_RSP, 0);
                                 break;

                             case GETCFG_MID:
                                 SvrSendRsp(svr_rx_pcb, GETCFG_RSP, 0);
                                 break;

                             case SETCFG_MID:
                                 if(ec1_stat.sys_state < SYS_RUN_ST){  // only supported in Setup states
                                     // ptr to data block of RX msg
                                     pSetPortCfg = (tDIB_PORT_CFG_REC *)(ucBuf+MSG_HDR_LEN);   // ptr to RX data
                                     // copy structure
                                     for(i=0;i<16;i++){
                                         tds_port_cfg[i] = *pSetPortCfg;
                                         //pSetPortCfg += sizeof(tDIB_PORT_CFG_REC);
                                         pSetPortCfg ++;
                                     }

                                     // Save Cmd for later execution
                                     TdsCmd.cmd = SETCFG_MID;
                                     TdsCmd.rsp = SETCFG_RSP;
                                 }
                                 else {  // in RUN state - simply return current configuration
                                     if(svr_verbose >= 1){
                                        log_printf ("SETCFG cmd invalid in Run Mode");
                                     }
                                     SvrSendRsp(svr_rx_pcb, GETCFG_RSP, 0);
                                 }
                                 break;

                             case GETDEVCFG_MID:
                                 SvrSendRsp(svr_rx_pcb, GETDEVCFG_RSP, 0);
                                 break;

                             case SETSWILCK_MID:   // 411
//                            	 GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, GPIO_PIN_1);  // PB1 High
                                 // check for change of SW ILOCK State..
                                 btemp = (ec1_stat.tds_lock == TDSLOCK_ON) ? 1:0;   // Software Ilock state (0=Clear-Run, 1=Set-Stop)
                                 if(pSetCmdArg->cmd[0] == btemp) {
                                     // no change - do fast response
                                     SvrSendRsp(svr_rx_pcb, SETSWILCK_RSP, 0);

                                     // Still need to process cmd with CAN msg
                                     TdsCmd.cmd = SETSWILCK_MID;  // do cmd
                                     TdsCmd.rsp = 0;  // response not needed
                                     TdsCmd.arg = *pSetCmdArg;
                                 }
                                 else {  // change of state - need full processing
                                     // Save Cmd for later execution
                                     TdsCmd.cmd = SETSWILCK_MID;
                                     TdsCmd.rsp = SETSWILCK_RSP;  // response will come later..
                                     TdsCmd.arg = *pSetCmdArg;
                                 }
                                 break;


                             default:
                                 break;
                         }  // end switch()
                     }  // crc OK
                }  // header checks OK
            }
            // else Header too short error
            else {
                if(svr_verbose >= 1){
                    log_printf ("Hdr too short");
                }
            }

#if USE_TCP
            //
            // acknowledge that we received data
            //
            tcp_recved(svr_rx_pcb, svr_rx_pbuf->tot_len);  // include any possible chained pbufs
#endif

            //
            // Free up the pbuf.
            //
            pbuf_free(svr_rx_pbuf);
        }

        else {
            if(svr_verbose >= 1)
                log_printf ("SvrReceive SvrErr: %d", svr_rx_err);
        }

    }  // end svr_rx_flag


    // Print any changes to RX Overrun Counter
    if(svr_rx_overrun_cnt != old_ovr_cnt){
    	old_ovr_cnt = svr_rx_overrun_cnt;
        log_printf ("Svr_Overrun_Cnt:%u", old_ovr_cnt);

#if 0
        // Abort Connection
        abort_connection = 1;  // handle below
#endif
    }

    // Print any changes to TX Error Counter
    if(svr_tx_err_cnt != old_txerr_cnt){
    	old_txerr_cnt = svr_tx_err_cnt;
        log_printf ("Svr_TXERR_Cnt:%u", old_txerr_cnt);
    }

#if 0  // debug  only
    if(old_int_st != svr_int_st){
        old_int_st = svr_int_st;
        log_printf("Svr_Int_St: %04Xh", old_int_st);
    }
#endif

#if USE_UDP
    //*************************************************************
    //
    // Handle POLL callback
    // -executes every 1000mS
    // -Check for Connection IDLE timeout
    //*************************************************************
    if(svr_poll_flag){

		// log_printf ("SvrPoll");

		pSvrData = &g_SvrData; // Server Control Parameters

		if(pSvrData->eSvrState == STATE_SVR_CONNECTED){

			// if(svr_verbose >= 5)
			//  	log_printf ("SvrPoll");

			pSvrData->ulConnectionTimeout++;
#if 0
			if((pSvrData->ulMaxTimeout != 0) &&   // 0=timeout disabled
			   (pSvrData->ulConnectionTimeout > pSvrData->ulMaxTimeout)) {
#else   // use immediate changes from NVCFG menu
			if((svr_sck_tmout != 0) &&   // 0=timeout disabled
			   (pSvrData->ulConnectionTimeout > svr_sck_tmout)) {
#endif
				if(svr_verbose >= 1)
					log_printf ("SvrTimeout Abort");

				// disconnect remote IP addr (to allow a different client if needed)
				udp_disconnect(pSvrData->pConnectPCB);

				// Make sure BUSY flag is clear to allow new RX
				svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX

				pSvrData->eSvrState = STATE_SVR_LISTEN;
				if(svr_verbose >= 1)
					log_printf ("SvrHandler SvrState: LISTEN");
				pSvrData->ulConnectionTimeout = 0;
			}  // timeout
		}  // end CONNECTED

		svr_poll_flag = 0;
    }
#endif

#if USE_TCP
    //*************************************************************
    //
    // Handle TCP_POLL callback
    // -executes every 1000mS
    //
    //*************************************************************
    if(tcp_poll_flag){

        // log_printf ("TcpSvrPoll");

        pSvrData = tcp_poll_arg;

        //
        // We are operating as a server. Increment the timeout value and close
        // the connection if the configured timeout has been exceeded.
        //
        pSvrData->ulConnectionTimeout++;
        if((pSvrData->ulMaxTimeout != 0) &&
           (pSvrData->ulConnectionTimeout > pSvrData->ulMaxTimeout))
        {
            if(svr_verbose >= 1)
                log_printf ("TcpTimeout Abort");

            abort_connection = 1;   // handle below
        }  // end timeout


        // abort if timeout or RX Overrun
        if(abort_connection) {
            //
            // Close the connection.
            //
            tcp_abort(tcp_poll_pcb);

    #if 0
            // if we abort - do we need to also close
            // all of the callbacks????
            // (possibly tcp_abort() handles this??)

            //
            // Clear out all of the TCP callbacks.
            //
            tcp_arg(tcp_poll_pcb, NULL);
            tcp_sent(tcp_poll_pcb, NULL);
            tcp_recv(tcp_poll_pcb, NULL);
            tcp_err(tcp_poll_pcb, NULL);
            tcp_poll(tcp_poll_pcb, NULL, 1);

            //
            // Close the TCP connection.
            //
            tcp_close(tcp_poll_pcb);
    #endif

            // Make sure BUSY flag is clear to allow new RX
            svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX

            //
            // Clear out the session PCB.
            //
            pSvrData->pConnectPCB = NULL;

            if(pSvrData->eSvrState != STATE_SVR_LISTEN){
                pSvrData->eSvrState = STATE_SVR_LISTEN;
                if(svr_verbose >= 1)
                    log_printf ("TcpSvrPoll SvrState: LISTEN");
                pSvrData->ulConnectionTimeout = 0;
            }
        }  // end timeout
        tcp_poll_flag = 0;
    }  // end abort

#endif  // TCP

}

#if USE_UDP
/*
|-------------------------------------------------------------------------
|   UdpSvrReceive() - UDP Receive data call back function
|
|   This function is called when the lwIP UDP stack has an incoming
|   packet to be processed.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|   Here we save the ptrs to the RX data and allow the SvrUpdate()
|   function handle the data in the main thread.
|
|   Params:
|     arg    is a pointer to the SvrData struc
|     pcb    is a pointer to the TCP control structure.
|     p      is a pointer to the pbuf structure containing the packet data.
|     ip_addr is a pointer to the ip_addr structure containing the IP address of
|            the remote client
|    port    holds the Port of the remote client
|
|   Return:
|     none
|-------------------------------------------------------------------------
*/
void
UdpSvrReceive(void *arg, struct udp_pcb *pcb, struct pbuf *p, struct ip_addr *addr, u16_t port)
{
    // Don't process data here
    // Instead save arguments and process in main thread

    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2, GPIO_PIN_2);  // PB2 High

    // Save RX data ptrs (unless we are busy with previous command)
    if(!svr_busy_flag) {  // not already processing previous cmd
        svr_rx_arg = arg;   // save arg ptr
        svr_rx_pcb = pcb;   // save pcb ptr
        svr_rx_pbuf = p;    // save pbuf ptr
        svr_rx_ip_addr = *addr;
        svr_rx_port = port;
        svr_rx_err = ERR_OK;   // not used
        svr_rx_flag = 1;    // trigger action in SvrUpdate()
        svr_busy_flag = 1;  // 1=Cmd RX'd, TX is pending
    }
    else {   // Client shouldn't send new cmd until it gets response from last cmd!
    	svr_rx_overrun_cnt++;
    	// free up PBUF, since we are not going to process this data...
    	pbuf_free(p);
    }

}

#else
/*
|-------------------------------------------------------------------------
|   TcpSvrReceive() - TCP Receive data call back function
|
|   This function is called when the lwIP TCP/IP stack has an incoming
|   packet to be processed.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|   Params:
|     arg    is a pointer to the SvrData struc
|     pcb    is a pointer to the TCP control structure.
|     p      is a pointer to the pbuf structure containing the packet data.
|     err    is used to indicate if any errors are associated with the
|            incoming packet.
|
|   Return:
|     This function will return an lwIP defined error code.
|-------------------------------------------------------------------------
*/
static err_t
TcpSvrReceive(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    // Don't process data here
    // Instead save arguments and process in main thread

    // if not already processing data - save ptrs
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2, GPIO_PIN_2);  // PB2 High

    // If a NULL buffer is received, then Close connection
    if((err == ERR_OK) && (p == NULL)){
    	tcp_close_flag = 1;    // tell update() to close connection
        svr_rx_arg = arg;
        svr_rx_pcb = pcb;
        svr_rx_pbuf = p;
        svr_rx_err = err;
    }

    // Else see save RX data (unless we are busy with previous command)
    else if(!svr_busy_flag) {  // not already processing previous cmd
        svr_rx_flag = 1;
        svr_rx_arg = arg;
        svr_rx_pcb = pcb;
        svr_rx_pbuf = p;
        svr_rx_err = err;
        svr_busy_flag = 1;  // 1=Cmd RX'd, TX is pending
    }
    else {   // Client shouldn't send new cmd until it gets response from last cmd!
    	tcp_rx_overrun_cnt++;
    }
    // else ignore RX data??

    return(ERR_OK);
}

/*
|-------------------------------------------------------------------------
|   TcpSvrError() - TCP Error Callback function
|
|   This function is called when the lwIP TCP/IP stack has detected an
|   error.   The connection is no longer valid.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|   Params:
|     arg    is a pointer to the SvrData struc
|     err    is the error that was detected
|
|  Some errors:
|  #define ERR_ABRT       -4     Connection aborted.
|  #define ERR_RST        -5     Connection reset.
|  #define ERR_CLSD       -6     Connection closed.
|  #define ERR_CONN       -7     Not connected.
|
|   Return:
|     none
|-------------------------------------------------------------------------
*/
static void
TcpSvrError(void *arg, err_t err){
    // Pass to main line thread
    if(!tcp_err_flag){
        tcp_err_flag = 1;
        tcp_err_code = err;
        tcp_err_arg = arg;
    }
}




/*
|-------------------------------------------------------------------------
|   TcpSvrPoll() - TCP polling callback function
|
|   This function is called periodically and is used to re-establish
|   dropped client connections and to reset idle server connections.
|
|   This routine is called every 1000ms.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|   Params:
|     arg    is a pointer to the SvrData struc
|     pcb    is a pointer to the TCP control structure.
|
|   Return:
|     This function will return an lwIP defined error code.
|-------------------------------------------------------------------------
*/
static err_t
TcpSvrPoll(void *arg, struct tcp_pcb *pcb)
{
    if(!tcp_poll_flag){
        tcp_poll_flag = 1;
        tcp_poll_arg = arg;
        tcp_poll_pcb = pcb;
    }

    //
    // Return OK.
    //
    return(ERR_OK);
}


/*
|-------------------------------------------------------------------------
|   TcpSvrSent() - TCP Sent Data Call Back Function
|
|   This function is called when the lwIP TCP/IP stack has received an
|   Acknowledgment for the data that has been transmitted.
|
|   Params:
|     arg    is a pointer to the SvrData struc
|     pcb    is a pointer to the TCP control structure.
|     len    is the length of the data transmitted
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|   Return:
|     This function will return an lwIP defined error code.
|-------------------------------------------------------------------------
*/
static err_t
TcpSvrSent(void *arg, struct tcp_pcb *pcb, u16_t len)
{

    if(!tcp_sent_flag){
        tcp_sent_flag = 1;
        tcp_sent_arg = arg;
        tcp_sent_pcb = pcb;
        tcp_sent_len = len;
        tcp_sent_cnt++;
    }

    //
    // Return OK.
    //
    return(ERR_OK);
}


/*
|-------------------------------------------------------------------------
|  TcpSvrAccept() - TCP ACCEPT call back function
|
|  This function will be called by lwIP when a remote
|  connection is attempted.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|  params:
|    arg is a ptr to our SvrData data for this connection.
|    pcb is the pointer to the TCP control structure.
|    err is not used in this implementation.
|
|   Return:
|     This function will return an lwIP defined error code.
|       ERR_CONN = connection refused
|       ERR_OK = connection accepted
|
|  Note: We must handle connection here, as error return
|        must be set.   The SvrUpdate() function called from the
|        main() is only used to print status messages, triggered
|        from here.
|-------------------------------------------------------------------------
*/
static err_t
TcpSvrAccept(void *arg, struct tcp_pcb *pcb, err_t err)
{
    tSvrData *pSvrData;       // local ptr to server data structure

    pSvrData = arg;


    //
    // If we are not in the listening state, refuse this connection.
    //
    if(pSvrData->eSvrState != STATE_SVR_LISTEN)
    {
        tcp_accept_flag = 2;  // print "Refused.."
        //
        // If we already have a connection, kill it and start over.
        //
        return(ERR_CONN);     // refuse connection

    }

    //
    // Save the PCB for future reference.
    //
    pSvrData->pConnectPCB = pcb;

    //
    // Change SVR state to connected.
    //
    pSvrData->eSvrState = STATE_SVR_CONNECTED;
    tcp_accept_flag = 1;  // print "Connected.."

    //
    // Acknowledge that we have accepted this connection.
    //
    tcp_accepted(pcb);

    //
    // reset the connection timeout to 0.
    //
    pSvrData->ulConnectionTimeout = 0;

    //
    // Setup the TCP connection priority.
    //
    tcp_setprio(pcb, TCP_PRIO_MIN);

    //
    // Setup the TCP receive function.
    //
    tcp_recv(pcb, TcpSvrReceive);

    //
    // Setup the TCP error function.
    //
    tcp_err(pcb, TcpSvrError);

    //
    // Setup the TCP polling function/interval.
    //
    pSvrData->ulMaxTimeout = svr_sck_tmout;  // 0=No Timeout, else # seconds (from NVDAT)
    tcp_poll(pcb, TcpSvrPoll, (1000 / TCP_SLOW_INTERVAL));     // call poll func every 1000ms

    //
    // Setup the TCP sent callback function.
    //
    tcp_sent(pcb, TcpSvrSent);

    // Make sure BUSY flag is clear to allow new RX
    svr_busy_flag = 0;  // 0=Rsp sent, OK for next RX

    //
    // Return a success code.
    //
    return(ERR_OK);  // accept connection
}





#endif // TCP

/*
|-------------------------------------------------------------------------
|   SvrHandler() - Server Periodic Callback function
|
|   This function is called periodically (every 100mS) from the lwIP
|   context to handle periodic server tasks.
|
|   *** NOTE ***
|   This function is called from the lwIP Ethernet interrupt thread
|   ************
|
|-------------------------------------------------------------------------
*/
void SvrHandler(void)
{
#if USE_UDP
    static unsigned int tmrcnt;


	// Check for Connection Timeout
    //
    // We are operating as a server. Increment the timeout value and close
    // the connection if the configured timeout has been exceeded.
    //
    tmrcnt++;
    if(tmrcnt >= 10){  // every 1000msec check timeout
    	tmrcnt = 0;

    	svr_poll_flag = 1;   // check for timeout in main svr_update

    }  // end 1000msec

#endif // USE_UDP


}


/*
|-------------------------------------------------------------------------
|  Svr_Init() - Server initialization
|
|  This routine will open a TCP/IP socket in listen mode (server).
|
|  Call this routine once at startup from User App thread.
|-------------------------------------------------------------------------
*/
void Svr_Init(void)
{
#if USE_UDP
//	unsigned long ltemp;

	struct udp_pcb *pcb;    // temporary Protocol Control Block
    tSvrData *pSvrData;
//    struct ip_addr ip_addr;

    if(svr_verbose >= 1)
        log_printf ("Svr_Init - UDP Version");

    // Override normal INT enables
    EthernetIntEnable(ETH_BASE, ETH_INT_RX | ETH_INT_TX | ETH_INT_TXER);

#if 0  // debug
    ltemp = EthernetConfigGet(ETH_BASE);
    log_printf("EthConfig: %06Xh", ltemp);
    ltemp = HWREG(ETH_BASE + MAC_O_IM);
	console_printf("  IM:%04Xh", ltemp);
#endif

    // Server Control Parameter save structure
    pSvrData = &g_SvrData;


    // Set starting default values
    pSvrData->eSvrState = STATE_SVR_IDLE;   // temporary
    pSvrData->usSvrLocalPort = ELCC_PORT;
    pSvrData->ulConnectionTimeout = 0;      //
    pSvrData->ulMaxTimeout = svr_sck_tmout;  // from nvcfg, 0=No Timeout
    pSvrData->ucErrorCount = 0;
    pSvrData->ucReconnectCount = 0;
    pSvrData->ucConnectCount = 0;
    pSvrData->eLastErr = 0;

    // Open connection
    pcb = udp_new();                // allocate new PCB

    //
    // Save the PCB for future reference.
    //
    pSvrData->pConnectPCB = pcb;

    // allow connection from any LOCAL network IP (our IP)
    udp_bind(pcb, IP_ADDR_ANY, pSvrData->usSvrLocalPort);

    if(svr_verbose >= 2){
    	log_printf("UDP bind to Local:");
    	DisplayIPAddress(pcb->local_ip.addr);
    	console_printf(":%u", pcb->local_port);
    }

#if 0
    //
    // setup remote client IP & Port
    //  - use Hard connection to Remote (pre-known IP:PORT)
    //
	ip_addr.addr = nv_tds_ip;   // from nvcfg menu
    udp_connect(pcb, &ip_addr, TDS_PORT);
    if(svr_verbose >= 2){
    	log_printf("UDP connect to Remote:");
    	DisplayIPAddress(pcb->remote_ip.addr);
    	console_printf(":%u", pcb->remote_port);
    }
#endif

    //
    // Setup UDP Receive callback function
    //
    udp_recv(pcb, UdpSvrReceive, &g_SvrData);

    pSvrData->eSvrState = STATE_SVR_LISTEN;
    if(svr_verbose >= 1)
        log_printf ("Svr_Init SvrState: LISTEN");


    // Wait for client connection, then Accept
#else   // TCP

	void *pcb;    // temporary Protocol Control Block
    tSvrData *pSvrData;

    if(svr_verbose >= 1)
        log_printf ("Svr_Init - TCP Version");

    // Server Control Parameter save structure
    pSvrData = &g_SvrData;


    // Set starting default values
    pSvrData->pConnectPCB = NULL;
    pSvrData->pListenPCB = NULL;
    pSvrData->eSvrState = STATE_SVR_LISTEN;
    pSvrData->usSvrLocalPort = ELCC_PORT;
    pSvrData->ulConnectionTimeout = svr_sck_tmout;
    pSvrData->ulMaxTimeout = 0;  // 0=No Timeout
    pSvrData->ucErrorCount = 0;
    pSvrData->ucReconnectCount = 0;
    pSvrData->ucConnectCount = 0;
    pSvrData->eLastErr = 0;

    // Open connection
    pcb = tcp_new();                // allocate new PCB

    // allow connection from ANY local addresses (in case we have multiple network connections) on our PORT
    tcp_bind(pcb, IP_ADDR_ANY, pSvrData->usSvrLocalPort);

    // Request port listen
    pcb = tcp_listen(pcb);          // Note: new pcb assigned (smaller block)
    pSvrData->pListenPCB = pcb;     // remember assigned PCB
    pSvrData->eSvrState = STATE_SVR_LISTEN;
    if(svr_verbose >= 1)
        log_printf ("Tcp_Svr_Init SvrState: LISTEN");

    //
    // Save the requested information and set the TCP callback functions
    // and arguments.
    //
    tcp_arg(pcb, &g_SvrData);       // pass back SvrData on each callback
    tcp_accept(pcb, TcpSvrAccept);    // function to call to accept


    // Wait for client connection, then Accept

#endif
}

/*
|-------------------------------------------------------------------------
|
|   CalcCcittCrc16() - CRC-16 Calc
|
|-------------------------------------------------------------------------
*/
static unsigned short crcTable[256] =
         { 0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,   /* 0 */
           0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,   /* 8 */
           0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,   // 16
           0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,   // 24
           0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,   // 32
           0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,   // 40
           0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,   // 48
           0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,   // 56
           0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,   // 64
           0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,   // 72
           0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,   // 80
           0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,   // 88
           0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,   // 96
           0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,   // 104
           0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,   // 112
           0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,   // 120
           0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,   // 128
           0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,   // 136
           0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,   // 144
           0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,   // 152
           0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,   // 160
           0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,   // 168
           0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,   // 176
           0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,   // 184
           0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,   // 192
           0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,   // 200
           0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,   // 208
           0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,   // 216
           0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,   // 224
           0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,   // 232
           0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,   // 240
           0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0 }; // 248


unsigned short CalcCcittCrc16 (unsigned int len, unsigned int o, void* ss)
{
   int i;
   unsigned short t, c, crc = 0;
   unsigned char* s = ((unsigned char *) ss) + o;

   if ( (ss == 0) || (len == 0) )  return 0;

   for ( i = 0 ; i < len ; i++ )
   {
      c = ((unsigned short) s[i]) & 0xff;
      t = (crc >> 8) ^ c;
      crc = ((crc << 8) ^ crcTable[t]);
   }

   return crc;
}

/*
|------------------------------------------------------------------
|   SvrCmdRsp() -  Send Response to TDS after CMD executes
|
|  This function is called after handling a TDS cmd which
|  requires EC CAN message updates.
|
|------------------------------------------------------------------
*/
void SvrCmdRsp(unsigned short rsp, unsigned char sel)
{
    SvrSendRsp(g_SvrData.pConnectPCB, rsp, sel);

}

// end DevSvr.C

