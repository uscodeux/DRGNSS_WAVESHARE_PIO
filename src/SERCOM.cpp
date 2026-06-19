/******************************************************************************
Seraial Command Modul
******************************************************************************/

/* includes   ****************************************************************/
#include <Arduino.h>
#include <HardwareSerial.h>
#include "imu.h"
#include "trk.h"
#include "novram.h"

/* forward declarations ******************************************************/
void fkt_headoff(int argc, char **argv);
void fkt_ticks2m(int argc, char **argv);
void fkt_distmin(int argc, char **argv);
void fkt_m2pixel(int argc, char **argv);
void fkt_log(int argc, char **argv);
void fkt_trk(int argc, char **argv);
void fkt_trkclr(int argc, char **argv);
void fkt_imu(int argc, char **argv);
void fkt_eefirst(int argc, char **argv);
void fkt_reset(int argc, char **argv);
void fkt_help(int argc, char **argv);
int  sercom_extractsymbols(char *buf, char **sym, int maxsym);
void strtoupper(char *str);
char sercom_cmdlinecmp(char *tab, char *sym, char n);

/* constants  ****************************************************************/
#define CMDLINE_MAXARGS 	16			/*MC max amount of arguments */ 
#define CMD_BUFSIZE			40			/*MC Grösse des String Buffers */  

/* macros     ****************************************************************/
/* types      ****************************************************************/
/*TD structure of a command table element */
typedef struct cmdtab_type
{
	char	*name;						/* Command Name */
	void	(*function)(int, char **);	/* Function Pointer */
	
} CMDTAB_TYPE;
/*END TD */

/* variables  ****************************************************************/  

/*VD Command string buffer */
char		cmd_buffer[CMD_BUFSIZE];
char		*cmd_symbols[CMDLINE_MAXARGS];
/*END*/

/*VD commands table */
#define CMD_ANZ	11
CMDTAB_TYPE	sercom_cmdtab[] =
{
	{ "HEADOFF",	fkt_headoff		},
	{ "TICKS2M",	fkt_ticks2m		},
	{ "DISTMIN",	fkt_distmin		},
	{ "M2PIXEL",	fkt_m2pixel		},
	{ "LOG",		fkt_log			},
	{ "TRK",		fkt_trk			},
	{ "TRKCLR",		fkt_trkclr		},
	{ "IMU",		fkt_imu 		},
	{ "EEFIRST",	fkt_eefirst		},
	{ "RESET",		fkt_reset 		},
	{ "HELP",		fkt_help 		},
}; 
/*END*/

// flag for active logging
bool			cmd_logon = false;

// extern vars
extern float 	imu_headoff;	
extern float 	trk_ticks2m;	
extern float 	trk_distmin;	
extern float 	gfx_m2pixel;	

extern bool	 	imu_task_disable;

/* prototypes ****************************************************************/
/* functions  ****************************************************************/


/*******************************************************************************
FD BT Command (endless) Loop
*******************************************************************************/
void 	sercom_loop (void)
{
		int		anz = 0;
		bool	found;
		bool	prompt = true;
		char	serin_char;	
	  	int		fertig = 0;
	 	int		ix = 0;
	 	int		i;
	
		while ( !Serial )	
			delay(1000); 
		Serial.println("\r\nDRGNSS Command Interface");										

		while (1)
		{		
			if (prompt == true)
			{
				// Print Prompt 
				Serial.print("\r\nDRGNSS>");
				prompt = false;
			}

			// get command string
			if ( Serial.available() )
			{
				serin_char = Serial.read();
			
				switch (serin_char)
				{
				case '\0': 	;
				case '\r': 	cmd_buffer[ix] = 0;
				   	   		fertig = 1;
				case '\n': 	break;
			
				default  : 	if ( serin_char < 0x20)
				   						break;
				   	  	 		if (ix < CMD_BUFSIZE-1)
				        			cmd_buffer[ix++] = serin_char;
				   	   	 		break;
				}		
			}
			else
			{
				vTaskDelay(20 / portTICK_PERIOD_MS);
				continue;
			}	
			
			if ( fertig )
			{
				// re-init commandline get vars
				fertig 	= 0;
				ix  	= 0;
				prompt 	= true;
		
				// extract cmd + args from linebuf
				anz = sercom_extractsymbols(cmd_buffer, cmd_symbols, CMDLINE_MAXARGS);
				if (anz == 0)
					continue;						
		
				// convert command to upper case letters
				strtoupper(cmd_symbols[0]);
				
				// command search & execute 
				found = false;
				for (i = 0; i < CMD_ANZ; i++)
					if ( !sercom_cmdlinecmp(sercom_cmdtab[i].name, cmd_symbols[0], strlen(sercom_cmdtab[i].name)) )
					{
						(*sercom_cmdtab[i].function)(anz, cmd_symbols);
						found = true;
						break;
					}
			
				// Command not found */	
				if (found == false)
				{
					Serial.println("\r\ncommand not found !");					
				}

			}	// if fertig			
		}  // end while 1
			
}


/******************************************************************************
FD Serial2 (IMU) to Serial  Bridge
******************************************************************************/
void fkt_imu(int argc, char **argv) 
{
	Serial.println("\r\nconnecting Serial to IMU until reset");
	imu_sercom_bridge();
}


/******************************************************************************
FD Heading Offset Commnand
******************************************************************************/
void	fkt_headoff (int argc, char **argv) 
{
	if (argc == 2)
	{
		imu_headoff = atof(argv[1]);	
		novram_write_headoff();
	}	

	Serial.print("\r\nheadoff ");
	Serial.println(imu_headoff);
}


/******************************************************************************
FD Ticks 2 meter Commnand
******************************************************************************/
void	fkt_ticks2m (int argc, char **argv) 
{
	if (argc == 2)
	{
		trk_ticks2m = atof(argv[1]);	
		novram_write_ticks2m();
	}	

	Serial.print("\r\nticks2m ");
	Serial.println(trk_ticks2m);
}


/******************************************************************************
FD Distmin Commnand
******************************************************************************/
void	fkt_distmin (int argc, char **argv) 
{
	if (argc == 2)
	{
		trk_distmin = atof(argv[1]);	
		novram_write_distmin();
	}	

	Serial.print("\r\ndistmin ");
	Serial.println(trk_distmin);
}


/******************************************************************************
FD m2pixel Commnand
******************************************************************************/
void	fkt_m2pixel (int argc, char **argv) 
{
	if (argc == 2)
	{
		gfx_m2pixel = atof(argv[1]);	
		novram_write_m2pixel();
	}	

	Serial.print("\r\nm2pixel ");
	Serial.println(gfx_m2pixel);
}


/******************************************************************************
FD Log Commnand
******************************************************************************/
void	fkt_log (int argc, char **argv) 
{
	if (argc == 2)
	{
		if ( !strcmp("on", argv[1]) || !strcmp("ON", argv[1]) )
			cmd_logon = true;
		else
			cmd_logon = false;
	}	

	Serial.print("\r\nlog ");
	Serial.println( (cmd_logon == true) ? "on" : "off");
}


/*******************************************************************************
FD BT Logging output
*******************************************************************************/
Stream *serlog (void)   
{
	if (cmd_logon == false)
		return NULL;
	else
		return &Serial;		
}


/******************************************************************************
FD TRK Commnand: Output Track 
******************************************************************************/
void	fkt_trk (int argc, char **argv) 
{
		trk_print_all(&Serial);
}


/******************************************************************************
FD TRKCLR Commnand: Clear Track
******************************************************************************/
void	fkt_trkclr (int argc, char **argv) 
{
 	Serial.println("\r\nTrack Clear");
	trk_init();
}


/******************************************************************************
FD EEFIRST Commnand = set eeprom defaults
******************************************************************************/
void	fkt_eefirst (int argc, char **argv) 
{
 	Serial.println("\r\nSet eeprom defaults:");
	
	imu_headoff 	= 0.0;		
	trk_ticks2m 	= 0.15;	
	trk_distmin 	= 2.0;	
	gfx_m2pixel 	= 1.0;	
	
	novram_write_headoff();
	novram_write_ticks2m();
	novram_write_distmin();
	novram_write_m2pixel();

	Serial.print("headoff ");
	Serial.println(imu_headoff);
	Serial.print("ticks2m ");
	Serial.println(trk_ticks2m);
	Serial.print("distmin ");
	Serial.println(trk_distmin);
	Serial.print("m2pixel ");
	Serial.println(gfx_m2pixel);	
	
}


/******************************************************************************
FD Reset Commnand
******************************************************************************/
void	fkt_reset (int argc, char **argv) 
{
 	Serial.println("\r\nESP RESTART ... ");
	vTaskDelay(2000 / portTICK_PERIOD_MS);	
	ESP.restart();
}


/******************************************************************************
FD Help Command
******************************************************************************/
void	fkt_help (int argc, char **argv)
{
	unsigned int		i;

	Serial.println("\r\nAVAILABLE DEBUG COMMANDS:");

	/*FA dump all available cserlogds */
	for (i = 0; i < CMD_ANZ; i++)
			Serial.println(sercom_cmdtab[i].name);
} 


/******************************************************************************
FD Extract symbols out of a linebuffer and built a symboltable
******************************************************************************/
int	sercom_extractsymbols (
		char		*linebuf,	/*FP input linebuffer */
		char		**symbuf,	/*FP empty symboltable */
		int			symbuflen)	/*FP length of symbol buffer */
{
	int symno = 0;

	while( *linebuf )
	{
		while (*linebuf == ' ') /* purge trailing blanks */
			linebuf++;

		if (*linebuf == '"')
		{
			linebuf++;
			symbuf[symno++] = linebuf;
			while (*linebuf != '"' && *linebuf)
			{
				*linebuf = toupper(*linebuf);
				linebuf++;
			}
		}
		else
		{
			symbuf[symno++] = linebuf;
			while (*linebuf != ' ' && *linebuf != ',' && *linebuf)
				linebuf++;
		}

		if (*linebuf == '\0')
			break;
		*linebuf++ = '\0';
		if (symno == symbuflen)
			break;
	}  /* end while *linebuf */

	return symno;			/*FR count of extracted symbols */

}


/******************************************************************************
FD my command compare function
******************************************************************************/
char	sercom_cmdlinecmp (
    	char		*tab,	/*FP cmd tab kann auch klein sein */
    	char		*sym,	/*FP symbolchar immer gross */
    	char		n)	/*FP max size of string chars to compare */
{
	unsigned int i;
	
	for (i = 0; i < n; i++)
	{
		if (*tab == '\0' || *sym == '\0')
			break;

		if ( !(*tab == *sym || toupper(*tab) == *sym) )
			break;

		tab++;
		sym++;
	}
	return *tab - *sym; 		/*FR != 0, strings different */

}


/******************************************************************************
FD converts string to upper case letters
******************************************************************************/
void		strtoupper (char *str)		/*FP string */
{
	while( *str )
	{
		*str = toupper(*str);
		str++;
	}
}


