/*
|==================================================================
|  Tcp_Svr.h  -  defines for Tcp_Svr.C
|==================================================================
*/

#ifndef DEVSVR_H_
#define DEVSVR_H_

#ifdef  DEVSVR_C
  #define   _EXTRN_          // inside DEVSVR.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif

#define  USE_UDP  1         // 0=TCP, 1=UDP
#define  USE_TCP  (!USE_UDP)  // 1=TCP, 0=UDP

typedef enum
{
    //
    //! The TCP session is idle.  No connection has been attempted, nor has it
    //! been configured to listen on any port.
    //
    STATE_SVR_IDLE,

    //
    //! The TCP session is listening (server mode).
    //
    STATE_SVR_LISTEN,

    //
    //! The TCP session is connected.
    //
    STATE_SVR_CONNECTED,
}
tSvrState;

//
//   Structure to hold various control parameters for Dev Server
//   This struc is passed to all callback functions during the
//   server activities.
//
typedef struct
{

	//
    //! This value holds the pointer to the TCP PCB associated with this
    //! connected Server session (client).
    //
#if USE_UDP
    struct udp_pcb *pConnectPCB;
#else
    struct tcp_pcb *pConnectPCB;
#endif

#if !USE_UDP   // TCP only
    //
    //! This value holds the pointer to the TCP PCB associated with this
    //! listening Server session.
    //
    struct tcp_pcb *pListenPCB;
#endif
    //
    //! The current state of the Svr session.
    //
    tSvrState eSvrState;

    //
    //! The listen port for the server
    //
    unsigned short usSvrLocalPort;

    //
    //! A counter for the TCP connection timeout.
    //
    unsigned long ulConnectionTimeout;

    //
    //! The max time for TCP connection timeout counter.
    //
    unsigned long ulMaxTimeout;

    //
    //! Debug and diagnostic counters.
    //
    unsigned char ucErrorCount;
    unsigned char ucReconnectCount;
    unsigned char ucConnectCount;

    //
    //! The last error reported by lwIP while attempting to make a connection.
    //
    err_t eLastErr;
}
tSvrData;



/* globals */
_EXTRN_ unsigned short svr_verbose;    // Verbose printout level 0-5
_EXTRN_ unsigned short svr_sck_tmout;  // socket timeout limit (x10Msec)



#define  MSG_HDR_LEN        16    // message header size (bytes)
#define  MSG_SYNC_DAT   0x1616    // message SYNC pattern
#define  TDS_ID           1001    // TDS device ID
#define  ELCC_ID          2001    // ELCC device ID
#define  ELCC_PORT        5002    // Default IP Port of server

#if USE_UDP
#define  TDS_PORT         5002     // Default IP Port of TDS Client (normally same as ELCC_PORT)
#endif

typedef struct
{
    unsigned short msg_sync_pat;    // Sync pattern: 0x1616
    unsigned short msg_crc;         // CRC of entire message
    unsigned short msg_did;         // Message Destination ID
    unsigned short msg_sid;         // Message Source ID
    unsigned short msg_tid1;        // Message Transaction ID#1
    unsigned short msg_tid2;        // Message Transaction ID#1
    unsigned short msg_mid;         // Message ID  (action command)
    unsigned short msg_len;         // Message body length (bytes)

} tMsgHdr;

_EXTRN_ unsigned short tds_tid1;   // hold TID values from RX cmd
_EXTRN_ unsigned short tds_tid2;

typedef struct
{
    unsigned char Entity;       // 0: Software entity: 0-5
    unsigned char VerMinor;     // 1: Software Version Minor 0..99
    unsigned char VerMajor;     // 2: Software Version Major 0..9
    unsigned char VerDay;       // 3: Version Day of Month, 0..31
    unsigned char VerMonth;     // 4: Version Month of Year, 1..12
    unsigned char VerYear;      // 5: Version Year after 2000 (0..99)
    unsigned char BoardRev;     // 6: Board Revision code
    unsigned char SB1;          // 7: spare
    unsigned short Serial;      // 8-9: Serial Number 0..65535
    unsigned short SW2;         // 10-11: reserved
} tGetVersion;


typedef struct
{
    unsigned char state;        // 0: Port State code
    unsigned char fault;        // 1: Port Fault code
    unsigned char estop;        // 2: Port Estop status
    unsigned char ilock;        // 3: Port ilock status
    unsigned char dio;          // 4: Digital I/O status
    unsigned char cflg;         // 5: Change Flags
    unsigned char s1;           // 6: Spare
    unsigned char s2;           // 7: Spare

} tPortStat;


typedef struct
{
    unsigned char sys_estop;         // 0: system E-Stop State (0=Clear-Run, 1=Set-Stop)
    unsigned char sys_ilock;         // 1: system interlock state (0=Clear-Run, 1=Set-Stop)
    unsigned char elcc_state;        // 2: ELCC Operational State
    unsigned char cfg_valid;         // 3: 1=ELCC Configuration is valid
    unsigned char local_mode;        // 4: 1=Local Front Panel Mode, 0=Remote TDS mode
    unsigned char elcc_fault;        // 5: ELCC Fault Code (0=none)
    unsigned short elcc_fault_ext;   // 6,7: Extended Fault code
    unsigned char sw_ilock;          // 8: Software Ilock state (0=Clear-Run, 1=Set-Stop)
    unsigned char ready_state;       // 9: Readiness state
    unsigned short rsv1;             // 10-11: Reserved WORD 1
    unsigned short rsv2;             // 12-13: Reserved WORD 2
    unsigned short rsv3;             // 14-15: Reserved WORD 3
    tPortStat pstat[16];             // 16x Port Status


} tGetStatus;

typedef struct
{
    unsigned char port;          // 0: Port # 1-16
    unsigned char s1;            // 1: spare byte
    unsigned short serno;        // 2-3: device serial number
    unsigned short id;           // 4-5: device ID
    unsigned char escap;         // 6: Estop Capabilities
    unsigned char lkcap;         // 7: Lock Capabilities
    unsigned char r1;            // 8: reserved cap
    unsigned char r2;            // 9: reserved cap
    unsigned char r3;            // 10: reserved cap
    unsigned char r4;            // 11: reserved cap
    unsigned char ver_minor;     // 12: Version Minor (0-99)
    unsigned char ver_major;     // 13: Version Major (0-9)
    unsigned char ver_day;       // 14: Version Day of Month (1-31)
    unsigned char ver_mon;       // 15: Version Month of year (1-12)
    unsigned char ver_year;      // 16: Version Year of century (0-99), base year 2000
    unsigned char ver_hwcfg;     // 17: Version HW Cfg + protocol
    unsigned char s2;            // 18: Spare pad
    unsigned char s3;            // 19: Spare pad
    char name[20];               // 20-39: Device Name (ASCII)
} tGetDevProp;


typedef struct
{
    unsigned short id;           // 0-1: device ID
    unsigned char escap;         // 2: Estop Capabilities
    unsigned char lkcap;         // 3: Lock Capabilities
    unsigned short s1;           // 4-5: spare WORD
    unsigned short s2;           // 6-7: spare WORD
} tPortCfg;

typedef struct
{
    tPortCfg pcfg[16];           // hold 16 ports config
} tGetPortCfg;



typedef struct
{
    unsigned char cmd[4];         // hold 4 byte cmd arg
} tSetCmdArg;

typedef struct
{
    unsigned short cmd;
    unsigned short rsp;
    tSetCmdArg arg;
} tTdsCmd;
_EXTRN_ tTdsCmd TdsCmd;    // cmd ready to execute from TDS

_EXTRN_ unsigned int tds_lock_enb;   // bit mask for lock enables

#define  NULL_MID               0   // No command
#define  PING_MID             101   // Ping Command
#define  PING_RSP             102   // Ping Response
#define  GETSTAT_MID          111   // Get Status command
#define  GETSTAT_RSP          112   // Get Status Response
#define  GETVERS_MID          121   // Get Version command
#define  GETVERS_RSP          122   // Get Version Response
#define  REBOOT_MID           131   // Reboot Server command
#define  REBOOT_RSP           132   // Reboot Server Response
#define  SETMODE_MID          221   // Set Setup/Run Mode command
#define  SETMODE_RSP          222   // Set Setup/Run Mode response
#define  CLRFLTS_MID          231   // Clear ELCC Faults command
#define  CLRFLTS_RSP          232   // Clear ELCC Faults response
#define  SETDOUT_MID          261   // Set Digital Output States command
#define  SETDOUT_RSP          262   // Set Digital Output States response
#define  PLSDOUT_MID          271   // Pulse Digital Output States command
#define  PLSDOUT_RSP          272   // Pulse Digital Output States response
#define  GETDEVINFO_MID       301   // Get Device Property command
#define  GETDEVINFO_RSP       302   // Get Device Property response
#define  SETENB_MID           321   // Set Interlock Enables command
#define  SETENB_RSP           322   // Set Interlock Enables response
#define  GETTIME_MID          331   // Get ELCC Time command
#define  GETTIME_RSP          332   // Get ELCC Time response
#define  SETTIME_MID          341   // Set ELCC Time command
#define  SETTIME_RSP          342   // Set ELCC Time response
#define  GETCFG_MID           351   // Get ELCC Configuration command
#define  GETCFG_RSP           352   // Get ELCC Configuration response
#define  SETCFG_MID           361   // Set ELCC Configuration command
#define  SETCFG_RSP           362   // Set ELCC Configuration response
#define  GETDEVCFG_MID        371   // Get Device Configuration command
#define  GETDEVCFG_RSP        372   // Get Device Configuration response
#define  SETSWILCK_MID        411   // Set Software Interlock  command
#define  SETSWILCK_RSP        412   // Set Software Interlock response


void Svr_Init(void);
void SvrSendNow(void);
void SvrHandler(void);
unsigned short CalcCcittCrc16 (unsigned int len, unsigned int o, void* ss);
void SvrCmdRsp(unsigned short rsp, unsigned char sel);
void SvrUpdate(void);

#undef  _EXTRN_

#endif /* DEVSVR_H_ */
