/*
 * ConsoleTask.h
 *
 *  Created on: Oct 14, 2010
 *      Author: Steve Taylor
 */

#ifndef CONSOLETASK_H_
#define CONSOLETASK_H_

#ifdef  CON_C
  #define   _EXTRN_          // inside ConsoleTask.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif

#define  ESC      0x1B
#define  CNTL_A   ('A' - 0x40)
#define  CNTL_C   ('C' - 0x40)
#define  CNTL_R   ('R' - 0x40)
#define  CNTL_S   ('S' - 0x40)
#define  CNTL_X   ('X' - 0x40)


// Global String buffer for general usage
#define SBUFLEN  80
_EXTRN_ char sbuf[SBUFLEN];
_EXTRN_ int elcc_console_mode;   // 1=Console communicates with ELCC, 0=Normal Local Console

// External prototypes - (not sure why <string.h> doesn't provide this)
int  strcasecmp(const char *, const char *);
char *strlwr(char *);


int Cmd_help(int argc, char *argv[]);
void console_init(void);
void console_update(void);
char console_putc(char c);
void console_newline(void);
int get_int(int *val);
int wait_str(void);   // return 0:not ready, 1:string ready
char *con_gets(char *s, int mxlen);
void wait_tx(void);
int stat_cmd(int argc, char *argv[]);
void elcc_console_update(void);
int elcc_cmd(int argc, char *argv[]);
int log_printf(const char *pcString, ...);
int console_printf(const char *pcString, ...);
void log_newline(void);
unsigned char console_getc(void);


#undef  _EXTRN_

#endif /* CONSOLETASK_H_ */
