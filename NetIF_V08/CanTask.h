/*
 * CanTask.h
 *
 *  Created on: Aug 18, 2010
 *      Author: Steve Taylor
 */

#ifndef CANTASK_H_
#define CANTASK_H_

#ifdef  CAN_C
  #define   _EXTRN_          // inside CAN.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif

/* globals */
_EXTRN_ unsigned short can_verbose;    // Verbose printout level 0-5
_EXTRN_ unsigned short can_send_flag;  // 1=request resend of all CAN data

//  Action Commands
/* Common Commands */
#define   ACT_NOP        0x00     // NoOp - echo data
#define   ACT_RST        0x01     // Reset device
#define   ACT_GET_VER    0x02     // request SW Version
#define   ACT_SET_CFG    0x03     // Set Config parameter
#define   ACT_GET_CFG    0x04     // Get Config Parameter

// Action Cmds from NC
#define   ACT_SW_LOCK    0x20     // Software Interlock Heartbeat
#define   ACT_RUN_MODE   0x21     // Set Setup/Run Mode
#define   ACT_CLR_FLT    0x22     // Clear Faults
#define   ACT_SET_DOUT   0x23     // Set Digital Outputs
#define   ACT_PLS_DOUT   0x24     // Pulse Digital Outputs
#define   ACT_SET_ENB    0x25     // Set Lock Enables
#define   ACT_SET_PCFG   0x26     // Set Port Config
#define   ACT_GET_PCFG   0x27     // Get Port Config
#define   ACT_SAV_PCFG   0x28     // Save Port Config to NV
#define   ACT_CLR_RST    0x29     // Clear Reset Flag
#define   ACT_RESEND     0x2A     // Resend all CAN data



/* Prototypes for CanTask functions */
void can_task_init(void);
void can_task_update(void);
int can_cmd(int argc, char *argv[]);
unsigned short can_send_nc1(void);
void can_show_stat(void);
void can_decode_ec1(unsigned char msg_buf[]);
void can_clear_ec1(void);
void can_shw_ec1_status(void);
void can_decode_ec2(unsigned char msg_buf[]);
void can_clear_ec2(void);
void can_decode_db1(unsigned ch, unsigned char msg_buf[]);
void can_clear_db1(unsigned ch);
void can_flush_db1_fifo(void);
void can_decode_db2(unsigned ch, unsigned char msg_buf[]);
void can_clear_db2(unsigned ch);
void can_decode_db3(unsigned ch, unsigned char msg_buf[]);
void can_clear_db3(unsigned ch);
void can_decode_db4(unsigned ch, unsigned char msg_buf[]);
void can_clear_db4(unsigned ch);
int can_send_act(unsigned short cmd, unsigned short subcmd, unsigned short val1, unsigned short val2, unsigned short val3);
void can_decode_ec8(unsigned char msgbuf[]);
int can_act_idle(void);
void can_act_wait(void);
void can_send(void);
void can_set_vers(BYTE msgbuf[]);
unsigned short can_rst_ds(void);
int can_get_es_ver(unsigned short sel);
int can_get_ds_ver(unsigned short sel);
void can_send_nc9(void);
void can_decode_ds4(unsigned char msg_buf[]);



#undef  _EXTRN_

#endif /* CANTASK_H_ */
