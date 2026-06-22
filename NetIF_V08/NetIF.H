/*
 * NetIF.H
 *
 *  Created on: Aug 17, 2010
 *      Author: Steve Taylor
 */

#ifndef NETIF_H_
#define NETIF_H_

#ifdef  MAIN_C
  #define   _EXTRN_          // inside CAN.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif

/*  Version numbers follow form of:  x.yy
 |      x = major version:  0..9
 |      y = minor version: 00..99
 */
#define Version_Name   "NetIF"
#define Version_Major  0x00
#define Version_Minor  0x09
#define Version_Year    12    /* base year 2000 */
#define Version_Month   10    /* Oct */
#define Version_Day     10
#define Version_Cfg      0    /* HW Config */

#define USE_CFG_VALID    0    /* 1=Send CFG_VALID in ELCC status message */

// Global Project Defines
typedef unsigned int   UINT32;
typedef signed int     INT32;
typedef unsigned short UINT16;
typedef unsigned short WORD;
typedef signed short   INT16;
typedef unsigned char  UINT8;
typedef signed char    INT8;
typedef unsigned char  BYTE;



/*** Helper Macros ***/
#if !defined(LOWBYTE)
  #define LOWBYTE(word)   ((BYTE)( (word)&0xFF) )
  #define HIGHBYTE(word)  (LOWBYTE( (word)>>8 ) )
  #define DIM(x)          (sizeof(x) / sizeof(x[0]))
#endif

// *** Globals ***
_EXTRN_ volatile int   timer;       /* 10msec tick timer  */

typedef  unsigned int  tELCCTime;     // Time of Day - # of seconds past Jan 1, 1970
_EXTRN_ volatile tELCCTime  elcc_time;      /* time of day, # of seconds past Jan 1, 1970 */
_EXTRN_ volatile unsigned long   elcc_msec;  /* msec between seconds */
_EXTRN_ WORD tod_interval;    // interval between Time of Day printouts (sec)
_EXTRN_ INT16 gmt_offset;     // # of hours GMT offset (-8=PST)
_EXTRN_ BYTE shw_spm;        // 1=show timestamp each log print

_EXTRN_ WORD wdog_period;    // Watchdog Period (msec, 0=Disable) */
_EXTRN_ unsigned int wdog_enb;  // 1=Watch is enabled
_EXTRN_ unsigned long reset_cause;  // reset cause flags

// NVCFG parameters
_EXTRN_ BYTE nv_dhcp_enable;          // 0=Use Static IP, 1=Enable DHCP, 2=AUTO IP
_EXTRN_ unsigned long nv_static_ip;   // static IP
_EXTRN_ unsigned long nv_gateway_ip;  // Gateway IP
_EXTRN_ unsigned long nv_subnetmask;  // Subnet Mask
_EXTRN_ BYTE nv_emac_addr[6];
_EXTRN_ BYTE nv_mac_def[6]            // default load value
#ifdef  MAIN_C
        = {0x00, 0x90, 0x23, 0x03, 0x01, 0x01}
#endif
;


//
// NC Status values
//
_EXTRN_ BYTE nc_state;
   #define    NC_IDLE_ST      0   // IDLE (no EC Comm)
   #define    NC_INIT_ST      1   // Init (reading EC data)
   #define    NC_RUN_ST       2   // RUN (EC Comm OK)
   #define    NC_SET_CFG_ST   3   // sending new PORT config to EC
   #define    NC_TDS_CMD_ST   4   // execute TDS Cmd

#define NUM_NCST   5
_EXTRN_ const char  * ncst_nam[]
  #ifdef MAIN_C
    = {
   "NC_IDLE   ",         /*  0  */
   "NC_INIT   ",         /*  1  */
   "NC_RUN    ",         /*  2  */
   "NC_SETCFG ",         /*  3  */
   "NC_TDSCMD ",         /*  4  */
   "NC_??St   ",         /*  5  */
   }
  #endif
;


_EXTRN_ BYTE nc_error;

_EXTRN_ BYTE tds_link;
   #define TDS_LINK_NONE      0   // no network (unplugged)
   #define TDS_LINK_LISTEN    1   // waiting for remote connection
   #define TDS_LINK_CONN      2   // Remote connection OK
   #define TDS_LINK_FAULT     3   // link fault?

_EXTRN_ unsigned short port_cfg_cnt;   // counts # of Port CFG items received during init

//
//  Define structure to hold EC1 status
//
typedef struct
{
    BYTE sys_flags;   // system flags
    BYTE sys_state;   // system state
    BYTE sys_fault;   // system fault code
// ** not used values **
//    BYTE cpuok_lamp;   // CPU OK Lamp state
//    BYTE pwr_lamp;     // POWER lamp state
//    BYTE stat_lamp;    // STAT lamp state
//    BYTE tds_link;     // TDS Link state
// *********************
    BYTE tds_lock;     // TDS Lock state
    BYTE sys_ready;    // System Readiness state
    WORD fault_val;    // System Fault Value
}
tEC1_STAT;

// sys_flags
#define  RESET_FLAG         0x01   // 1=EC recently reset
#define  SYS_02             0x02   // spare
#define  SYS_04             0x04   // spare
#define  BYPASS_MODE        0x08   // 1=one or more locks are bypassed
#define  LOCAL_MODE         0x10   // 1=Local Front Panel Control
#define  CFG_VALID          0x20   // 1=Configuration is Valid
#define  SYS_LOCK           0x40   // 1=System Lock Asserted
#define  SYS_ESTOP          0x80   // 1=System E-Stop Asserted

// sys_state
#define  SYS_INIT_ST     0    // System Initializing
#define  SYS_SVC_ST      1    // Service Mode
#define  SYS_SETUP_ST    2    // Setup Mode
#define  SYS_RUN_ST      3    // Run Mode

// sys_ready state
#define  RDY_NRDY         0    // Not ready for run (Init or fault)
#define  RDY_RUN_OK       1    // Ready for Run State
#define  RDY_DEV_STOP     2    // One or more devices set Stop
#define  RDY_SWLOCK_OK    3    // Ready for SW Ilock (all devices clear)
#define  RDY_REMOTE_RUN   4    // Remote RUN State (all clear)
#define  RDY_LOCAL_RUN    5    // Local RUN state (all clear)



// cpuok_lamp
// pwr_lamp
// stat_lamp
#define  LAMP_OFF            0     // Lamp OFF
#define  LAMP_ORG            1     // Org Lamp
#define  LAMP_BLU            2     // Blue Lamp
#define  LAMP_FLSH_ORG       3     // Flashing Org Lamp
#define  LAMP_FLSH_BLU       4     // Flashing Blu Lamp

// tds_lock
#define  TDSLOCK_UNUSED      0     // LOCK not used (lamp off)
#define  TDSLOCK_ON          1     // LOCK ON (lamp ORG)
#define  TDSLOCK_OFF         2     // LOCK OFF (lamp BLU)

// tds_link
#define  TDSLINK_NONE        0     // No Network (lamp off)
#define  TDSLINK_LISTEN      1     // Listening (ORG)
#define  TDSLINK_CONN        2     // Connected (BLU)
#define  TDSLINK_FAULT       3     // Link Fault (Flash Org)

// Hold EC1 status
_EXTRN_ tEC1_STAT  ec1_stat;

#define NUM_SYSST   5
_EXTRN_ const char  * sysst_nam[]
  #ifdef MAIN_C
    = {
   "InitSt  ",         /*  0  */
   "SvcSt   ",         /*  1  */
   "SetupSt ",         /*  2  */
   "RunSt   ",         /*  3  */
   "??St    ",         /*  4  */
   }
  #endif
;

_EXTRN_ unsigned short tds_new_cfg;   // 1=TDS sent new port config
_EXTRN_ unsigned short wait_ec1_flag;  // 1=Wait for EC1 to arrive
_EXTRN_ unsigned int wait_delay;      // # of 10msec delay cycles to wait before response

//
//  Define structure device Version data
//
typedef struct
{
    unsigned char minor;    // Minor Version (0-99)
    unsigned char major;    // Major Version (0-9)
    unsigned char day;      // version Day of Month (1-31)
    unsigned char month;    // Version Month of year (1-12)
    unsigned char year;     // Version year of century (0-99)
    unsigned short serno;   // 16-bit serial number
    unsigned char hwcfg;	// Protocol + Hardware configuration
}
tDevVers;
// hold EC Version
_EXTRN_ tDevVers  ec_vers;        // store EC version here
_EXTRN_ tDevVers  ec_boot_vers;   // store EC Boot Version here
_EXTRN_ tDevVers  fp_vers;        // store FP version here
_EXTRN_ tDevVers  fp_boot_vers;   // store FP Boot version here

// names for each device version
_EXTRN_ const char  * dev_vers_nam[]
  #ifdef MAIN_C
    = {
   "EC App ",         /*  0  */
   "EC Boot ",        /*  1  */
   "NC App ",         /*  2  */
   "NC Boot ",        /*  3  */
   "FP App ",         /*  4  */
   "FP boot ",        /*  5  */
   }
  #endif
;


// Location of Boot Versions
//       0x007FFF:  BOOT_END
//       0x007FFF:  Checksum High Byte
//       0x007FFE:  Checksum Low Byte
//       0x007FFD:  Version_Major
//       0x007FFC:  Version_Minor
//       0x007FFB:  Version_Year (0-99)
//       0x007FFA:  Version_Month (1-12)
//       0x007FF9:  Version_Day (1-31)
//       0x007FF8:  Version_CFG (0-255)
#define BOOT_VERS_ADDR  0x00007FF8
typedef struct
{
    unsigned char minor;    // Minor Version (0-99)
    unsigned char major;    // Major Version (0-9)
    unsigned char day;      // version Day of Month (1-31)
    unsigned char month;    // Version Month of year (1-12)
    unsigned char year;     // Version year of century (0-99)
    unsigned short cfg;     // HW Cfg (0-255)
}
tBootVers;
// hold Boot Version
_EXTRN_ tBootVers  boot_vers;   // store BOOT version here


// *** Prototypes ***
int rst_cmd(int argc, char *argv[]);
void do_reset(unsigned sel);
void delay(int dly);
void show_nc_vers(void);
void show_nc_serno(void);
void get_nc_boot_vers(void);
void show_nc_boot_vers(void);
int ver_cmd(int argc, char *argv[]);
void set_nc_state(unsigned short new_st);
void elcc_update(void);
void set_tds_link(BYTE new_link);
void shw_ec_ver(void);
void shw_ec_boot_ver(void);
void shw_fp_ver(void);
void shw_fp_boot_ver(void);
void shw_ver(const char *devnam, tDevVers *pvers);
void shw_time_of_day(void);
void wdog_init(void);
void wdog_clear(void);
void show_reset_cause(long reset_cause);
void DisplayIPAddress(unsigned long ipaddr);


#undef  _EXTRN_

#endif /* NETIF_H_ */
