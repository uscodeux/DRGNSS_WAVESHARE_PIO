/******************************************************************************
Tracker defines
******************************************************************************/
#ifndef TRK_H
#define TRK_H

// Konstanten
#define PI 					3.1415926535897932384626433832795
#define TRK_BUFSIZE			1000

// Types
typedef struct kartes
{
	double		x;			// x Achse
	double		y;			// y Achse
} KARTES;

typedef struct polar
{
	double	rho;
	double	phi;		
} POLAR;

typedef struct track
{       
	int		ix; 
	double	meter;
	KARTES  buf[TRK_BUFSIZE];       
} TRACK;

// Prototypes
void 	trk_init(void);
void 	trk_loop(void);
void 	trk_insert_point(double delta_meter, double heading);
void 	trk_print_all(Stream *Serp);
void 	kartes2polar (POLAR *pp, KARTES *kp);
void 	polar2kartes (KARTES *kp, POLAR *pp);
TRACK  	*trk_dat (void);
KARTES 	*trk_actual_point (void);
void 	trk_home (float *dist, float *bear);
double 	comp2phi (double compass);
double 	phi2comp (double phi);



#endif
