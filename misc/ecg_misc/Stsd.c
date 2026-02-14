// Major changes
//	Dejan Raskovic: 03/21/2002

#include <stdio.h>
#include <stdlib.h>

#define WRITE_SAMPLES 1

#define TST_FILE "C:\\Data\\ST-T\\Data\\e1301_mod_fs250.dat"
#define OUT_FILE "DRout.dat"		

//#define INT
#define FP

#define TRUE 1		// boolean values for the given system
#define FALSE 0

#define SAMPLES_FROM_BINARY 180000

#define FS_DEF 250			/* default sampling frequency */
#define INIT_SECONDS 5	/* time to initialize EKG variables */

#define MIN_RPK -999999
#define MAX			  99999

#define Z_TO_Y_DELAY	16
#define Y_TO_X_DELAY	 3

#define ST_MAX 40	//Maximum number of samples per ST_segment
#define NORMAL_ST 30	//Number of ST-segments used to determine normal 
#define ST_OFFSET 6
#define ST_VOTE 9
#define NORMAL 10
#define DANGER 800	//The area difference tolerance to detect ischemia

#define MAX_RP_VAL 5
#define MRP_INIT 10
#define MAX_SLOPE_VAL 10

/* Function prototypes */
void e_filter(int);
void WriteSamples(int, int, int, int, int); 
void compute_gamma(void);  
void correct_st(void);	//Function to correct the drift factor
void update_norm(void);
void compute_st_area(void);
void detect_ischemia(void); //Function to compare Normal with Current ST-segment
void baseline(void);
void baseline_missed(void); 
void max_baseline_candidate(void); 
void update_norm_st(float *,float *,int);
void ekg_init_var(void);		/* initialize variables */
void ekg_init(void);				/* initialize thresholds of real EKG */
void ekg_init_final(void);		/* initialize thresholds of real EKG */
int j_deflection(float *, int);
int rpeak(void);
int read_sample_DAT(FILE* infile);


FILE *instream;
FILE *fsamples;
FILE *frpk,*fst, *fsta, *isch;

int i,j;			/* loop counters */
int fs;						/* sampling frequency */

int init_threshold; 
long noise_estimate = 0;
int number_of_false_peaks = 0;  
int number_of_init_peaks = 0; 

int aveRRint=0; 
//float compute_gamma(float *,float *);
//void correct_st(float,float *,float,int,float *,int,int);

float st_norm[ST_MAX];
float st_seg[ST_MAX]; //Array to hold ST_segment point values
float old_st_seg[ST_MAX]; //Array to hold previous values of ST-seg
float cor_st_seg[ST_MAX];  //Array to hold corrected values of ST-seg

float gamma;		//Gamma to hold drift correction variable
float normal_st = 0.0;//The base area to compare ST-segment to
float st_area = 0.0;  //Total area of current ST-segment

int st_start_index = 0;  //Counter to keep track of how many ST-segments measured
int st_start=0;		//Variable to indicate start of ST_segment
int st_FLAG = 0;	//Flag to control filling of ST_seg array
int st_count = 0;		//Counter to set flag back to zero and fill ST_seg[]
int st_seg_count = 0;	//Keep track of how many ST-segments detected

int ischemia_flag = 0; //Variable used to alert patient of ischemic episode
int ischemia_count = 0; //Variable used to detect number of ischemic episode in a row

int ms80; //calculate as (80*fs)/1000 at 250 Hz = 80 ms
int ms60; //calculate as (60*fs)/1000 at 250 Hz = 60 ms
int ms40; //calculate as (40*fs)/1000 at 250 Hz = 40 ms
int ms10; //calculate as (10*fs)/1000 at 250 Hz 
int ms20; //calculate as (20*fs)/1000

long num_samp;			/* sample counter (time) */
int sample;				/* sample value */
int NewSlopeRise,OldSlopeRise;	/* boolean, signal slope */

unsigned int timer1=0; 
unsigned int timer2=0; 
unsigned int timer4=0; 
unsigned int timer5=0; 
unsigned int timer7=0; 
unsigned int timer8=0; 


#define ZFILT_LEN 2 
#define YFILT_LEN 50 
#define XFILT_LEN 25

int z[ZFILT_LEN]; 
int y[YFILT_LEN]; 
int x[XFILT_LEN];

int rp_det; 

int rp[MRP_INIT];				// last detected rpeak values
int rpt[MRP_INIT];			// last detected rpeak times (sample number)
int rr_intvs[MRP_INIT];	// last detected RR intervals
//int max[MRP_INIT];			// rpeak candidates
//int maxt[MRP_INIT];			// rpeak candidates - times
int max_candidate; 
int max_cand_time; 

int rrlowt;		// minimum expected time for RR peak (0.7*rrint)
int rrhight;	// maximum expected time for RR peak (1.3*rrint)
int rrmissedt;	// missed RR peak time (1.6*rrint)
int miss_flag;	// missed peak flag
int tstart;
int intv_num;	// number of r peaks detected

int npkf;		// noise peak estimate
int spkf;		// signal peak estimate
int peakf;		// r peak threshold

int avint;	// average R-R interval 

int bl2[MAX_RP_VAL];
int blsamp[MAX_RP_VAL];

int bl_max;   // baseline for the candidate
int blsamp_max; // sample, redundant


/*************************************
  Function:  Read Sample Data
**************************************/
int read_sample_DAT(FILE* infile) {
	
	short int c[2];

	if (fread(c,sizeof(signed short),2,infile)==2) 
//	if (fread(c,sizeof(signed short),1,infile)==1) 
		return(10*c[1]+8000); 
	else 
		return(MAX); 
}

/*************************************
	Function: Write Samples
**************************************/

void WriteSamples(int par1, int par2, int par3, int par4, int par5) {
	int buffer[5]; 
	 
	buffer[0] = par1; 
	buffer[1] = par2; 
	buffer[2] = par3; 
	buffer[3] = par4; 
	buffer[4] = par5; 
	fwrite(buffer, sizeof(int), 5, fsamples); 
}

/******************************
  Function:  E Filter
  *****************************/
void e_filter(int sample) {
	/* fixed point filter procedure
		x - input signal 
		y - filtered input signal
		z - special filter #1
		d - morph. filter d=mf(y)
		dz - morph. filter dz=mf(z)
	*/

	int i;
	double temp; 

	/* the latest sample is at index 0, all other are shifted */
	for (i=XFILT_LEN-1;i>0;i--) 
		x[i]=x[i-1];
	for (i=YFILT_LEN-1;i>0;i--) 
		y[i]=y[i-1];
	for (i=ZFILT_LEN-1;i>0;i--) 
		z[i]=z[i-1];
	

	x[0]=sample;

#ifdef INT
// NEW integer coefficients for filter coeff. with more decimal places
	temp=((long)85675*y[1])>>16;	//85675
	temp-=((long)32233*y[2])>>16;//32233
	temp+=((long)3023*x[0])>>16;	//3023
	temp+=((long)6047*x[1])>>16;	//6047
	temp+=((long)3023*x[2])>>16;	//3023
#endif

	//temp = 1.37*y[1] - 0.49*y[2] + 0.05*x[0] + 0.09*x[1] + 0.05*x[2];

# ifdef FP
	temp = 1.3073*y[1]-.49184*y[2]+.046133*x[0]+.092265*x[1]+.046133*x[2];
	if (temp > 0) 
		temp+=0.5; 
	else
		temp-=0.5; 
# endif

	y[0] = (int) temp; 

	z[0]=z[1]-(y[0]>>5)+y[16]-y[17]+(y[32]>>5);

}


/**********************************
  Function EKG Initialize Variable
***********************************/
void ekg_init_var( void ) {

	int i;

	/* initalize filter variables */
	for (i=0;i<XFILT_LEN;i++) 
		x[i]=0;
	for (i=0;i<YFILT_LEN;i++) 
		y[i]=0;
	for (i=0;i<ZFILT_LEN;i++) 
		z[i]=0;
	

	for (i=0;i<MRP_INIT;i++) 
		rr_intvs[i]=0;			

	miss_flag = FALSE;	/* set missed flag to false */
}


/**********************
  Function EKG Initialize
***********************/
void ekg_init(void) {	
	/* Initialize thresholds and other control variables,
		usually for the first 5 seconds */

		// check signal slope
	if (z[0]>z[1]) 
	  NewSlopeRise=TRUE;	
	else 
	  NewSlopeRise=FALSE;			

	if ( OldSlopeRise && !NewSlopeRise) {	// new peak detected
		if (z[1]>init_threshold) { // probable R peak
			// add in temporary order, shift old values
			for (i=MRP_INIT-1;i>0;i--) {
				rp[i]=rp[i-1];
				rpt[i]=rpt[i-1];
			}
			rp[0]=z[1];
			rpt[0]=num_samp;
			number_of_init_peaks++; 
		}
		else {
			noise_estimate += z[1]; 
			number_of_false_peaks++; 
		}
	}

	OldSlopeRise = NewSlopeRise;

}

/**********************
  Function EKG Initialize Final
  *********************/
void ekg_init_final(void) {	
	/* Initialize thresholds and other control variables */

	int temp2,i;

	temp2=0;
	for (i=0; i<number_of_init_peaks-1; i++) {
		rr_intvs[i] = rpt[i]-rpt[i+1]; 
		temp2+=rp[i];
	}
	npkf = noise_estimate/number_of_false_peaks; 
	spkf=temp2/number_of_init_peaks;
	peakf=npkf+((spkf-npkf)>>1);	// 50% margin between noise and signal

	rrlowt=rpt[0]+((45875*rr_intvs[0])>>16);
	rrhight=rpt[0]+((85196*rr_intvs[0])>>16);
	rrmissedt=rpt[0]+((104857*rr_intvs[0])>>16);
}

/*****************************
  Function: R Peak Detection
******************************/
int rpeak(void) {	
	/* R peak detection. Returns 
		- zero if not R peak 
		- RR distance in samples, if R peak
	*/

	int RRint;
	int avrp; 
	

	RRint=0;
	
	if (z[0]>z[1]) 
		NewSlopeRise=TRUE;		// rising
	else 
		NewSlopeRise=FALSE;		// falling

	if (num_samp>rrmissedt) { /* missed window passed */
	  timer1++; 
	  
		miss_flag = TRUE;
		/* must've missed the peak - find the largest
			value within the window */
		for (i=MAX_RP_VAL-1; i>0; i--) {
						// shift old rpeak values 
			rp[i]=rp[i-1];
			rpt[i]=rpt[i-1];
			rr_intvs[i]=rr_intvs[i-1];
			// calculate average interval
			//avint+=rr_intvs[i];
		}

		//instead of looking for minimum min,mint, I have only one: 
		rp[0] = max_candidate; 
		rpt[0] = max_cand_time; 

		intv_num++;

		RRint=rpt[0]-rpt[1];
		rr_intvs[0] = RRint;
		// don't take the last one into account
		//avint+=rr_intvs[0]; 
		avint = 0; 
		avrp = 0; 
		for (i=1; i<MAX_RP_VAL; i++) {
			avint+=rr_intvs[i]; 
			avrp+=rp[i]; 
		}
		avint/=(MAX_RP_VAL-1);
		avrp/=(MAX_RP_VAL-1);

		// update window variables
		// Use average rpeak amplitude, not taking the last one into account
    #ifdef INT
		rrlowt=rpt[1]+((435*avint)>>8);		// fixed point 0.7*RRint
		rrhight=rpt[1]+((589*avint)>>8);		// fixed point 1.3*RRint
		rrmissedt=rpt[1]+((656*avint)>>8);	// fixed point 1.6*RRint
		spkf=(int)(((long)(7*spkf+avrp))>>3); 
		peakf=npkf+((spkf-npkf)>>1);	// threshold 
    #endif

    #ifdef FP  
		rrlowt=rpt[1]+1.7*avint;		// fixed point 0.7*RRint
		rrhight=rpt[1]+2.3*avint;		// fixed point 1.3*RRint
		rrmissedt=rpt[1]+2.6*avint;	// fixed point 1.6*RRint
		spkf = 0.125*avrp + 0.875*spkf; 
		peakf=npkf+((spkf-npkf)/2.0);	// threshold 
    #endif
    
    // set the baseline, use the baseline for the largest candidate
    baseline_missed(); 

    //STOP_TIMER(); 
	  //timer = 0; // I'm not looking for this measurement
	}

	else {
    timer2++; 
		// still not passed rrmissedt
		if (OldSlopeRise && !NewSlopeRise) {
			// new local maximum detected
			if (z[1]<peakf) {	
				timer4++; 
				// this is noise
				npkf=(int)(((long)(7*npkf+z[1]))>>3); 
				// update max if within window
				if ((z[0] > max_candidate) && (num_samp >= rrlowt) && (num_samp <= rrhight))  {
					timer5++; 
					max_candidate=z[0];
					max_cand_time=num_samp;
					// set the baseline candidate that corresponds to this local maximum
          max_baseline_candidate(); 
				}
			}
			else {
				// this might be an Rpeak, check if it is within window
				if (num_samp >= rrlowt) {
			    timer7++; 
					rp_det = x[Y_TO_X_DELAY+Z_TO_Y_DELAY+1]; 

					RRint=num_samp-rpt[0];		// latest RR interval
					tstart=num_samp;	// this is current R peak for future reference

					/**ST Segment begins 60ms later**/
					//old_st_start = st_start; 
					st_start = tstart + ms60 - Z_TO_Y_DELAY; //beginning of ST_segment 60ms after Rpeak at 250Hz
					st_FLAG = 1; //set flag to store next 40 values(referenced in main()

					st_start_index++;  //ST-segments detected index counter
				
					intv_num++;			// update number of r peaks detected
					
					avint = 0; 
					// update rr intervals
					for (i=MAX_RP_VAL-1; i>0; i--) {
						// shift old rpeak values 
						rr_intvs[i]=rr_intvs[i-1];
						avint+= rr_intvs[i]; 
					}
					rr_intvs[0] = RRint; 
					avint+= RRint; 
					avint/=MAX_RP_VAL; 

					// update window variables
					//rrlowt=num_samp + ((45875*RRint)>>16); // fixed point 0.7*RRint
					//rrhight=num_samp+((85196*RRint)>>16);		// fixed point 1.3*RRint
					//rrmissedt=num_samp+((104857*RRint)>>16);	// fixed point 1.6*RRint
		
					//rrlowt=num_samp+(7*avint)/10;		// fixed point 0.7*RRint
					//rrhight=num_samp+(13*avint)/10;		// fixed point 1.3*RRint
					//rrmissedt=num_samp+(16*avint)/10;	// fixed point 1.6*RRint

          #ifdef INT
          #if 0
          // version that WORKS (but it's wrong)
					rrlowt=num_samp + ((long)(45875*avint)>>16); // fixed point 0.7*RRint
					rrhight=num_samp+((long)(85196*avint)>>16);		// fixed point 1.3*RRint
					rrmissedt=num_samp+((long)(104857*avint)>>16);	// fixed point 1.6*RRint
					spkf=(int)(((long)(7*spkf+z[1]))>>3); 
					peakf=npkf+((spkf-npkf)>>1);	// threshold 
					#endif
					rrlowt=num_samp + (((long)45875*avint)>>16); // fixed point 0.7*RRint
					rrhight=num_samp+(((long)85196*avint)>>16);		// fixed point 1.3*RRint
					rrmissedt=num_samp+(((long)104857*avint)>>16);	// fixed point 1.6*RRint
					spkf=(int)((((long)7*spkf+z[1]))>>3); 
					peakf=npkf+((spkf-npkf)>>1);	// threshold 
          #endif

          #ifdef FP          
					rrlowt=num_samp + 0.7*avint; // fixed point 0.7*RRint
					rrhight=num_samp+1.3*avint;		// fixed point 1.3*RRint
					rrmissedt=num_samp+1.6*avint;	// fixed point 1.6*RRint
		      spkf = 0.125*z[1] + 0.875*spkf; 
					peakf=npkf+((spkf-npkf)/2.0);	// threshold 
          #endif
          
					miss_flag=FALSE;

					for (i=MAX_RP_VAL-1;i>0;i--) {
						rp[i]=rp[i-1];
						rpt[i]=rpt[i-1];
					}
					rp[0]=z[0];
					rpt[0]=num_samp;

					/* clear out the MAX array, get ready for next peak */

						max_candidate=MIN_RPK;
						max_cand_time=0;

					baseline();
          //P1OUT &= ~BIT5;
          //STOP_TIMER(); 
          //P1OUT &= ~BIT5;
				}
				else {
		  	  timer8; 
					// I detected peak larger than peakf, but it is not within window
					// until now, it was placed in max array, 
					// but rejected later because it was outside window
					// It didn't affect npkf
					// I SHOULD DO NOTHING
        //STOP_TIMER(); 
        //timer = 0; 
				}

			} // end of z[1] >= peakf
		} // end of "is it local max"
	} // end of else of "have I passed window?"

	OldSlopeRise = NewSlopeRise;
						
	return(RRint);
}

void baseline_missed(void) {

	for (i=MAX_RP_VAL-1; i>0; i--) 	{
		bl2[i]=bl2[i-1];
		blsamp[i]=blsamp[i-1];
	}

  bl2[0] = bl_max; 
  blsamp[0] = blsamp_max; 
}

void max_baseline_candidate(void) {
	int bli;
	int stop;

	int segment; 

	bli=ms80;
	stop=ms80+ms10;

	stop = ms80+ms20; 
	segment = 0; 
	for (bli = ms80; bli<stop; bli++) 
		segment += y[bli+Z_TO_Y_DELAY]; 
	bl_max = segment/(stop-ms80); 
	blsamp_max=num_samp-ms80-Z_TO_Y_DELAY;

}//end function

/**********************
  Function:  Baseline
  *********************/
void baseline() {
	int bli;
	int stop;

	int segment; 

	bli=ms80;
	stop=ms80+ms10;

	for (i=MAX_RP_VAL-1; i>0; i--) 	{
		bl2[i]=bl2[i-1];
		blsamp[i]=blsamp[i-1];
	}

	stop = ms80+ms20; 
	segment = 0; 
	for (bli = ms80; bli<stop; bli++) 
		segment += y[bli+Z_TO_Y_DELAY]; 
	
	bl2[0] = segment/(stop-ms80); 
	blsamp[0]=num_samp-ms80-Z_TO_Y_DELAY;

}//end function

 
 /*****************
  Function:  Compute gamma value
  ****************/
void compute_gamma(){
	gamma = ((float)bl2[0]-(float)bl2[1])/((float)blsamp[0]-(float)blsamp[1]);

}


/**********************
  Function: Correct ST
  Purpose:  Correct the drift
  *********************/
void correct_st(void) 
{
	int s;
	int old_st_start = rpt[1] - 1; 
	
	for(s=0; s < ST_MAX; s++)//Correct the drift of the ST_segment values
		cor_st_seg[s] = old_st_seg[s] - gamma*((old_st_start + s) - blsamp[1])-bl2[1];
	
}

/**********************
  Function: update_norm_st()
  Purpose:  Set the normal 
  *********************/
void update_norm(void){
	int n; 
		// THE QUESTION IS: do I use corrected segment for normal average segment?
		for (n=0; n<ST_MAX; n++) 
			// st_norm[n] += (cor_st_seg[n]-bl2[1]); 
			st_norm[n] += cor_st_seg[n]; 
		if (st_seg_count == (NORMAL_ST+ST_OFFSET)) {
			normal_st = 0; 
			for (n=0; n<ST_MAX; n++) {
				st_norm[n] /= NORMAL_ST; 
				normal_st+=st_norm[n]; 
			}
			// calculate average RRint
			for (n=0; n<5; n++) 
				aveRRint += rr_intvs[i]; 
			aveRRint/=5; 

		}

}//end update_normal


/**********************
  Function:  j_deflection()
  *********************/
/*void j_deflection(void){
//int j_deflection(float rst[75], int st_start) {
	float slope;
	int j_point,i,j_start,j_start2,done;
	j_start=0;
	j_start2=0;
	slope=0.0;
	j_point=0;
	done=0;

	for (i=0;i<71;i++) {
		slope=(float)((rst[i+4]-rst[i+3])/(.004));
		if ((abs(slope)<1250) & (j_start==0)) j_start=i;
		if ((j_start!=0) & (j_start2==0) & (done==0)) {
			if (abs(slope)>2500) j_start2=i;
			}
		if ((j_start2!=0) & (abs(slope)<1250) & (done==0)) {
			j_point=i;
			done=1;
			}
		if ((i==30+st_start) & (done==0)) {
			j_point=j_start;
			done=1;
			}
		}
	return j_point+5;
}//end j_deflection()


/************************
   Function:  compute_st_area()
*************************/
void compute_st_area(void){
	int i;

	st_area = 0.0; 
	for (i = 0; i < ST_MAX; i++) 
		//st_area += (cor_st_seg[i]-bl2[1]);
		st_area += cor_st_seg[i];
}


/************************
  Function:  detect_ischemia()
  Purpose:  Detect ischemic episode and Set Flag if one occurs
  *************************/
void detect_ischemia(void)
{
	// be careful, abs returns INT
	// fabs is part of math.h, which I'm trying to avoid
	
	if ((abs((int) normal_st - (int) st_area)) >= DANGER) {
		ischemia_flag = 1; 
		//printf("*"); 
	}
	else
		ischemia_flag = 0; 
}


/**********************
  Function:  MAIN
  *********************/
void main( void ){

	int RRint;
	int i;

	unsigned char First_time = TRUE; 
	unsigned char ischemia_started = FALSE; 
	int how_many; 

	int ischemia_vote = 0; 
	int votes = 0; 
	int segment_vote[3]; 

	int ave_sample;  
	int max_sample = MIN_RPK; 


	fs=FS_DEF;		// sampling frequency
	ms80 = (int)(80*fs)/1000; // at 250 Hz = 80ms
	ms10 = (int)(10*fs)/1000; // at 250 Hz = 10ms
	ms20 = (int)(20*fs)/1000; // at 250 Hz = 20ms
	ms40 = (int)(40*fs)/1000; // at 250 Hz = 40ms
	ms60 = (int)(60*fs)/1000; // at 250 Hz = 60ms

	ekg_init_var();		/* initialize variables */
	num_samp=1;			/* initialize sample counter */

	/* open input stream / sample file */
	if ((instream=fopen(TST_FILE,"rb"))==NULL) 
		printf("input file not opened\n");

	#if WRITE_SAMPLES	// test output?
	if ((fsamples=fopen(OUT_FILE,"wb"))==NULL) 
		printf("output file not opened\n");
	#endif
	
	ave_sample = 0; 
	/***** give filter time to initialize itself (steady inputs) */
	while ( num_samp < fs) {
		sample=read_sample_DAT(instream);
		e_filter(sample);		/* filter signal first */
		//ekg_init();		// <<------  DR is this OK ? Why is this commented? 
										// because it uses z[0], which is not being calculated yet
		num_samp++;

		#if WRITE_SAMPLES
		//rp_det = 0; 
		//WriteSamples(); 
		WriteSamples(x[0],y[0],z[0],bl2[0],0);
		#endif
	}
	

	// 2 seconds to calculate initial threshold
	while ( num_samp < 3 * fs) {
		sample=read_sample_DAT(instream);
		e_filter(sample);		/* filter signal first */
		if (z[0] > max_sample) max_sample = z[0]; 
		ave_sample+=z[0]; 

		num_samp++;

		#if WRITE_SAMPLES
		//rp_det = 0; 
		//WriteSamples(); 
		WriteSamples(x[0],y[0],z[0],bl2[0],0);
		#endif
	}
	
	ave_sample /= (2*fs); 
	init_threshold = (max_sample - ave_sample)/2 + ave_sample; 


	/***** Initialize thresholds and analyze EKG signal */
	// 1 x fs was spent to init filters, 2 x fs to calculate thresholds
	while ( num_samp < INIT_SECONDS*fs+3*fs) {
		sample=read_sample_DAT(instream);
		e_filter(sample);		/* filter signal first */
		ekg_init();
		num_samp++;

		#if WRITE_SAMPLES
		//rp_det = 0; 
		//WriteSamples();
		WriteSamples(x[0],y[0],z[0],bl2[0],0);
		#endif
	}

	/***** Finalize initialization of EKG signal */
	ekg_init_final();

	// control printing

	printf("        R-R interval: %d\n",rr_intvs[0]);
	printf("        noise pk est: %d\n",npkf);
	printf("        sig pk estmt: %d\n",spkf);
	printf("        init.  thold: %d\n",peakf);

	frpk=fopen("rpeaks.dat","w");

	/**write ST-seg values to a file**/
	fst = fopen("stseg.dat", "w");

	fsta = fopen("starea.dat", "w"); 

	isch = fopen("isch.dat", "w"); 


	/***** R peak detection and analysis */
  while ( num_samp < SAMPLES_FROM_BINARY) {
		sample=read_sample_DAT(instream); 
	//while ((sample=read_sample_DAT(instream)) != MAX) {
			e_filter(sample);		/* filter signal first */


			RRint=rpeak();	/* process R peaks */

			#if WRITE_SAMPLES
				// rp_det contains the amplitude of the last detected peak
				//WriteSamples(); 
				WriteSamples(x[0],y[0],z[0],bl2[0],rp_det);
				// clear rp_det for the next peak
				rp_det = 0; 
			#endif

			if(RRint>0) {

				fprintf(frpk, "%8d %8d\n",num_samp,RRint);	/* control printing */
			}

			if((st_FLAG == 1)&&((num_samp >= st_start) && (num_samp < (st_start + ST_MAX))))

				// when you enter this for the first time, you have to make sure that 
				// you haven't already past the starting point 
			{
				if (First_time) {
					// if you were late to detect R-peak 
					// take missed points in the ST-segment: y[1], y[2], etc. 
					First_time = FALSE; 
					how_many = num_samp - st_start; 
					
					for (st_count = 0; st_count < how_many; st_count++) 
						st_seg[st_count] = (float) y[how_many-st_count]; 
				}

					// If peak is detected at sample K, using Z filtered signal
					// then the corresponding Y sample is at K - Z_TO_Y_DELAY, which is 16
					// BUT, BUT, BUT, 
					// when st_start was calculated, some of this was taken into account 
					// and therefore, I have to use y[0]
					st_seg[st_count] = (float) (y[0]); 
					
					/****Print ST-segment values to a file*/
					//if(st_start_index > 2)//print corrected st-seg values to file after first calculations 
					//{
						//fprintf(fst, "  %.2lf \t %.2lf \t %.8lf\n", st_seg[st_count], old_st_seg[st_count], cor_st_seg[st_count]);	/* control printing */			
						//fprintf(fst, "  %.4lf\n", cor_st_seg[st_count]);	 			
					//}

					st_count++;

					if(st_count == ST_MAX) {
						First_time = TRUE; 
						st_seg_count++;		//Count the number of ST-segments detected

						// DR: this was at the end of baseline, 
						// but the problem is that the ST segment sometimes 
						// is not ready at that time 
						if (st_seg_count > 1) {
							compute_gamma();
							correct_st();
							compute_st_area();
							fprintf(fsta, "%f\t%f\t%f\n", cor_st_seg[0], st_area, (float) rpt[1]);  
							for (i=0; i<ST_MAX; i++) {
								//fprintf(fst, "%f\t%f\n", cor_st_seg[i]+bl2[0], (float) (i+st_start)); 
								fprintf(fst, "%f\t%f\t%f\n", cor_st_seg[i], cor_st_seg[i]-bl2[1], (float) (i+rpt[1]-Z_TO_Y_DELAY+15)); 
							}
						}

							// this might be a good place to copy st segment
						for (i=0; i<ST_MAX; i++) 
						old_st_seg[i] = st_seg[i]; 

						// fprintf(fst, "%");

						// I have to update normal corrected segment. 
						//if((st_seg_count-1) <= (NORMAL_ST+5))
							if((st_seg_count >= ST_OFFSET+1) && (st_seg_count <= NORMAL_ST+ST_OFFSET)) 
								update_norm();
					
						if (st_seg_count >= (NORMAL_ST+ST_OFFSET)) {
							detect_ischemia();
							ischemia_vote += ischemia_flag; 
							votes++; 
							// how many beats in 10 seconds? 10*fs/aveRRint	
							// this should be calculated before
							// if (votes == (10*fs/aveRRint))  {
							if (votes == (10*fs/avint))  {
								votes = 0; 
							
								segment_vote[2] = segment_vote[1]; 
								segment_vote[1] = segment_vote[0]; 
								segment_vote[0] = (ischemia_vote >= ST_VOTE); 
								fprintf(isch, "%d\t %d\t %d\n", ischemia_vote, segment_vote[0] + segment_vote[1] + segment_vote[2], rpt[1]); 
								ischemia_vote = 0; 
								if ((segment_vote[0] + segment_vote[1] + segment_vote[2]) == 3) {
									if (!ischemia_started) {
										printf("\nIschemia START: %d", rpt[1]); 
									}
									ischemia_started = TRUE; 
								}
								else {
									if (ischemia_started) {
										printf("\nIschemia END: %d\n", rpt[1]); 
										ischemia_started = FALSE; 
									}
								}

							}

							st_FLAG = 0;
							st_count = 0;
							st_area = 0;
						}

					}//end if ST = ST_MAX
//			} // end of if not first time
		}//end if with flag

		num_samp++;
	}//end while

		fclose(frpk);
		fclose(fst);
		fclose(fsta); 
		fclose(isch); 

		printf("%d\n%d\n%d\n%d\n%d\n%d\n", timer1, timer2, timer4, timer5, timer7, timer8); 
		printf("        Detected %d peaks.\n",timer1+timer7);

		fclose(instream);
		#if WRITE_SAMPLES
			fclose(fsamples);
		#endif


}//end main



