// Major changes
// Modified programs to accept Fs=500Hz and perform Rpeak detection only!
// Emil Jovanov 4/13/2006

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define INTERPOLATION 1
#define WRITE_SAMPLES 0
#define TRUE 1		// boolean values for the given system
#define FALSE 0

#define MAX_FILENAME_LENGTH 100
#define MAX_FILE_LINE_LENGTH 100
#define INI_FILE "ecg_rpeak.ini"
#define SAMPLES_FROM_BINARY 10000
#define FS_DEF 500			/* default sampling frequency */
#define INIT_SECONDS 5	/* time to initialize EKG variables */

#define MIN_RPK -999999
#define MAX			  99999

#define Z_TO_Y_DELAY	16
#define Y_TO_X_DELAY	 3

#define MAX_RP_VAL 5
#define MRP_INIT 10
#define MAX_SLOPE_VAL 10

/* Function prototypes */
void e_filter(float);
void WriteSamples(float, float, float, float, float); 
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
float read_sample_DAT(FILE* infile);
long rpeak_postprocessing(void);

time_t start,finish;

FILE *instream;
FILE *fsamples;
FILE *ini_file;	// contains list of all input and output files
FILE *frpk;

int i,j;			/* loop counters */
int fs;						/* sampling frequency */

float init_threshold; 
float noise_estimate = 0;
int number_of_false_peaks = 0;  
int number_of_init_peaks = 0; 

int aveRRint=0; 
//float compute_gamma(float *,float *);
//void correct_st(float,float *,float,int,float *,int,int);

float gamma;		//Gamma to hold drift correction variable

int ms80; //calculate as (80*fs)/1000 at 250 Hz = 80 ms
int ms60; //calculate as (60*fs)/1000 at 250 Hz = 60 ms
int ms40; //calculate as (40*fs)/1000 at 250 Hz = 40 ms
int ms10; //calculate as (10*fs)/1000 at 250 Hz 
int ms20; //calculate as (20*fs)/1000

long num_samp;			/* sample counter (time) */
long total_samples=0;

float sample;				/* sample value */
int NewSlopeRise,OldSlopeRise;	/* boolean, signal slope */

#define ZFILT_LEN 2 
#define YFILT_LEN 50 
#define XFILT_LEN 25

float z[ZFILT_LEN]; 
float y[YFILT_LEN]; 
float x[XFILT_LEN];

long rpind_processed; 

float rp[MRP_INIT];				// last detected rpeak values
long rpt[MRP_INIT];			// last detected rpeak times (sample number)
int rr_intvs[MRP_INIT];	// last detected RR intervals
float last_rp_value;	// amplitude of the last R peak
float max_candidate; 
long max_cand_time; 

long rrlowt;		// minimum expected time for RR peak (0.7*rrint)
long rrhight;	// maximum expected time for RR peak (1.3*rrint)
long rrmissedt;	// missed RR peak time (1.6*rrint)

int miss_flag;	// missed peak flag
int intv_num;	// number of r peaks detected
long tstart;

float npkf;		// noise peak estimate
float spkf;		// signal peak estimate
float peakf;		// r peak threshold

float avint;	// average R-R interval 

int bl2[MAX_RP_VAL];
int blsamp[MAX_RP_VAL];

int bl_max;   // baseline for the candidate
int blsamp_max; // sample, redundant


/*************************************
  Function:  Read Sample Data
**************************************/
float read_sample_DAT(FILE* infile) {
	
	float f;
	char line[MAX_FILE_LINE_LENGTH];

	fgets(line, MAX_FILE_LINE_LENGTH, infile);
	if (sscanf(line, "%f",&f) == 1)
		return f;
	else {
		printf("Error reading input file, bad data format \n\n");
		printf("Line: %s\n",line);
		printf("Sample number: %d\n",num_samp);
		exit(EXIT_FAILURE);
	}

}

/*************************************
  Function:  R peak postprocessing
**************************************/
long rpeak_postprocessing(void) {
/* Spline interpolation from Fs to Fs*2 
	function returns offset of the last Rpeak from num_samp
	
*/

	int i,rp_ind,intp_offset;
	float rmax,LeftCandidate, RightCandidate;

	// find candidate peak in the filtered y signal 
	rp_ind=15; rmax=-35000;
	for (i=16; i<24; i++) { 
		if (y[i] > rmax) {
			rp_ind=i;
			rmax=y[i];
		}
	}

	// update the latest rpeak value
	last_rp_value = rmax;

	// interpolate
	LeftCandidate =	(float)(0.59738597)*(y[rp_ind+1]+y[rp_ind])    \
				  + (float)(-0.11459156)*(y[rp_ind+2]+y[rp_ind-1]) \
				  + (float)(0.018032677)*(y[rp_ind+3]+y[rp_ind-2]);
	
	RightCandidate = (float)(0.59738597)*(y[rp_ind]+y[rp_ind-1])    \
				  +  (float)(-0.11459156)*(y[rp_ind+1]+y[rp_ind-2]) \
				  +  (float)(0.018032677)*(y[rp_ind+2]+y[rp_ind-3]);

	if (LeftCandidate > y[rp_ind])
		intp_offset= -1;	// Left Candidate
	else
		if (RightCandidate > y[rp_ind])
			intp_offset = +1;	// Right Candidate
		else
			intp_offset = 0;

#if INTERPOLATION
	return(2*(num_samp-rp_ind-Y_TO_X_DELAY)+intp_offset+1);
#else
	return(num_samp-rp_ind-Y_TO_X_DELAY+1);
#endif

}


/******************************
  Function:  E Filter
  *****************************/
void e_filter(float sample) {
	/* fixed point filter procedure
		x - input signal 
		y - filtered input signal
		z - special filter #1
	*/

	int i;

	/* the latest sample is at index 0, all other are shifted */
	for (i=XFILT_LEN-1;i>0;i--) 
		x[i]=x[i-1];
	for (i=YFILT_LEN-1;i>0;i--) 
		y[i]=y[i-1];
	for (i=ZFILT_LEN-1;i>0;i--) 
		z[i]=z[i-1];
	
	x[0]=sample;
	y[0] = (float)(1.3073*y[1]-.49184*y[2]+.046133*x[0]+.092265*x[1]+.046133*x[2]);
	z[0]=z[1]-(y[0]/32)+y[16]-y[17]+(y[32]/32);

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

	int i,num_good_peaks;
	float temp2;

	temp2=0;avint=0;
	num_good_peaks=number_of_init_peaks-1;
	for (i=0; i<num_good_peaks; i++) {
		rr_intvs[i] = rpt[i]-rpt[i+1]; 
		temp2+=rp[i];
		avint+= rr_intvs[i]; 
	}

	avint/=num_good_peaks; 
	npkf = noise_estimate/number_of_false_peaks; 
	spkf=temp2/number_of_init_peaks;
	peakf=npkf+(spkf-npkf)/2;	// 50% margin between noise and signal

	rrlowt=rpt[0]+(long)((float)0.7*avint);		// fixed point 0.7*RRint
	rrhight=rpt[0]+(long)((float)1.3*avint);		// fixed point 1.3*RRint
	rrmissedt=rpt[0]+(long)((float)1.6*avint);	// fixed point 1.6*RRint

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
	float avrp; 
	

	RRint=0;
	
	if (z[0]>z[1]) 
		NewSlopeRise=TRUE;		// rising
	else 
		NewSlopeRise=FALSE;		// falling

	if (num_samp>rrmissedt) { /* missed window passed */
	  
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

		RRint=(int)(rpt[0]-rpt[1]);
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
		rrlowt=rpt[1]+(long)((float)1.7*avint);		// fixed point 0.7*RRint
		rrhight=rpt[1]+(long)((float)2.3*avint);		// fixed point 1.3*RRint
		rrmissedt=rpt[1]+(long)((float)2.6*avint);	// fixed point 1.6*RRint
		spkf = (float)0.125*avrp + (float)0.875*spkf; 
		peakf=npkf+(spkf-npkf)/2;	// threshold 
    
    // set the baseline, use the baseline for the largest candidate
    //baseline_missed(); 

	}

	else {
		// still not passed rrmissedt
		if (OldSlopeRise && !NewSlopeRise) {
			// new local maximum detected
			if (z[1]<peakf) {	
				// this is noise
				npkf=(7*npkf+z[1])/8; 
				// update max if within window
				if ((z[0] > max_candidate) && (num_samp >= rrlowt) && (num_samp <= rrhight))  {
					max_candidate=z[0];
					max_cand_time=num_samp;
					// set the baseline candidate that corresponds to this local maximum
			        //max_baseline_candidate(); 
				}
			}
			else {
				// this might be an Rpeak, check if it is within window
				if (num_samp >= rrlowt) {
					RRint=num_samp-rpt[0];		// latest RR interval
					tstart=num_samp;	// this is current R peak for future reference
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

					rrlowt=num_samp + (long)((float)0.7*avint); // fixed point 0.7*RRint
					rrhight=num_samp+(long)((float)1.3*avint);		// fixed point 1.3*RRint
					rrmissedt=num_samp+(long)((float)1.6*avint);	// fixed point 1.6*RRint
					spkf = (float)0.125*z[1] + (float)0.875*spkf; 
					peakf= npkf+(spkf-npkf)/2;	// threshold 
          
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

					//baseline();
				}
				else {
					// I detected peak larger than peakf, but it is not within window
					// until now, it was placed in max array, 
					// but rejected later because it was outside window
					// It didn't affect npkf
					// I SHOULD DO NOTHING
				}

			} // end of z[1] >= peakf
		} // end of "is it local max"
	} // end of else of "have I passed window?"

	OldSlopeRise = NewSlopeRise;
						
	return(RRint);
} // end rpeak

void baseline_missed(void) {

	for (i=MAX_RP_VAL-1; i>0; i--) 	{
		bl2[i]=bl2[i-1];
		blsamp[i]=blsamp[i-1];
	}

  bl2[0] = bl_max; 
  blsamp[0] = blsamp_max; 
}


/**********************
  Function:  MAIN
  *********************/
void main(void){

  int RRint;
  char file_line[MAX_FILENAME_LENGTH];
  char in_file_name[MAX_FILENAME_LENGTH];
  int i,status;

  float ave_sample,ftmp;
  float max_sample = MIN_RPK; 

  fs=FS_DEF;		// sampling frequency
  ms80 = (int)(80*fs)/1000; // at 250 Hz = 80ms
  ms10 = (int)(10*fs)/1000; // at 250 Hz = 10ms
  ms20 = (int)(20*fs)/1000; // at 250 Hz = 20ms
  ms40 = (int)(40*fs)/1000; // at 250 Hz = 40ms
  ms60 = (int)(60*fs)/1000; // at 250 Hz = 60ms

  ekg_init_var();		/* initialize variables */
  num_samp=1;			/* initialize sample counter */

  /**********************************/
  /* open INI file */
  if ((ini_file=fopen(INI_FILE,"r"))==NULL) {
	printf("Initialization file %s could not be opened\n",INI_FILE);
	printf("Please create INI file with the list of input and output files\n");
	return;
  } 
		
  else {

	 printf("Reading configuration from %s file\n",INI_FILE);
	 fgets(file_line, MAX_FILENAME_LENGTH, ini_file); // skip comment line
	 while (file_line[0] != '-') {

		time( &start );	// measure elapsed time

		/* read file names of the first pair of files */
		fgets(file_line, MAX_FILENAME_LENGTH, ini_file); // get input file name

		// input file 
		if (file_line[0] == '-') 
			return;	// end of batch list
		else {
			i=0;
			while((file_line[i] != 10) && (i<MAX_FILENAME_LENGTH)) {
				in_file_name[i] = file_line[i];
				i++;
			}
			in_file_name[i]=0;

			if ((instream=fopen(in_file_name,"r"))==NULL) {
				printf("Input file %s could not be opened\n", file_line);
				return;
				}
			else 
				printf("*** \n");
				printf("Processing input file: %s\n", file_line);

		}
		// output file 
		fgets(file_line, MAX_FILENAME_LENGTH, ini_file);
		if (file_line[0] == '-') {
			fclose(instream);
			return;	// end of batch list
			}
		else {
			for (i=0;i<MAX_FILENAME_LENGTH;i++) {
				if (file_line[i] == 10)
					file_line[i]= 0;
				}
			if ((frpk=fopen(file_line,"w"))==NULL) {
				printf("Output file %s could not be opened\n", file_line);
				return;
				}
			else 
				printf("--> Output file: %s\n", file_line);
			}

		/***** R peak detection and analysis */
		fprintf(frpk, "nsamp\trpval\n");	/* 1st line - variable names */

		#if WRITE_SAMPLES	// test output?
		if ((fsamples=fopen(OUT_FILE,"w"))==NULL) 
			printf("output file not opened\n");
		#endif

		// skip DAT File header 
		for (i=1; i<19; i++)
			fgets(file_line,MAX_FILE_LINE_LENGTH,instream);

		ave_sample = 0; 
		/***** give filter time to initialize itself (steady inputs) */
		while ( num_samp < fs) {
			sample=read_sample_DAT(instream);
			e_filter(sample);		/* filter signal first */
			//ekg_init();		// <<------  DR is this OK ? Why is this commented? 
											// because it uses z[0], which is not being calculated yet
			num_samp++;

			#if WRITE_SAMPLES
			//WriteSamples(x[0],y[0],z[0],bl2[0],0);
			fprintf(fsamples, "%d %d %d\n", x[0],y[0],z[0]); 
			#endif
		}
		

		// 3 seconds to calculate initial threshold
		while ( num_samp < 3 * fs) {
			sample=read_sample_DAT(instream);

			e_filter(sample);		/* filter signal first */
			if (z[0] > max_sample) max_sample = z[0]; 
			ave_sample+=z[0]; 

			num_samp++;

			#if WRITE_SAMPLES
			//WriteSamples(); 
			fprintf(fsamples, "%f %f %f\n", x[0],y[0],z[0]); 
			#endif
		}
		
		ave_sample /= (2*fs); 
		init_threshold = (max_sample - ave_sample)/2 + ave_sample; 

		/***** Initialize thresholds and analyze EKG signal */
		// 1 x fs was spent to init filters, 3 x fs to calculate thresholds
		while ( num_samp < INIT_SECONDS*fs+3*fs) {
			sample=read_sample_DAT(instream);

			e_filter(sample);		/* filter signal first */
			ekg_init();
			num_samp++;

			#if WRITE_SAMPLES
			//WriteSamples();
			fprintf(fsamples, "%f %f %f\n", x[0],y[0],z[0]); 
			#endif
		}

		/***** Finalize initialization of EKG signal */
		ekg_init_final();

		// control printing 
		printf("\tAverage init RR interval: %.2f ms (HR %.2f bpm)\n",avint*2, 30000/avint);

		/********************************/	
		/***** let's start all over *****/
		/********************************/	
		// rewind and count the number of samples
		status=fseek(instream, 0L, SEEK_SET);
		if( status ) {
			perror( "Fseek failed" );
			return;
		}

		// skip DAT File header 
		for (i=1; i<19; i++)
			fgets(file_line,MAX_FILE_LINE_LENGTH,instream);

		do {
			fgets(file_line,MAX_FILE_LINE_LENGTH,instream);
			total_samples++;
		} while(!feof(instream) && (sscanf(file_line, "%f",&ftmp) == 1));
		total_samples--;
		total_samples--;

		// control printing
		printf("\tTotal samples %d\n",total_samples);

		rrlowt=0; // from now
		rrhight=(long)((float)1.5*fs); // for 1.5 seconds
		rrmissedt=(long)((float)2*fs); // after 2 sec I missed it 

		for (i=MAX_RP_VAL;i>=0;i--) {
			if (rpt[i] > 0) 
				rpt[i]-=num_samp;
		}

		status=fseek(instream, 0L, SEEK_SET);
		if( status ) {
			perror( "Fseek failed" );
			return;
		}

		// skip DAT File header 
		for (i=1; i<19; i++)
			fgets(file_line,MAX_FILE_LINE_LENGTH,instream);

		/***** start processing from the beginning *****/
		num_samp=0;
		while ( (num_samp < total_samples) && !feof(instream)) {
			sample=read_sample_DAT(instream); 
			if (num_samp >1230748)
				num_samp++;

			e_filter(sample);		/* filter signal first */

			RRint=rpeak();	/* process R peaks */

			#if WRITE_SAMPLES
				//WriteSamples(); 
				fprintf(fsamples, "%d %d %d\n", x[0],y[0],z[0]); 
				// clear rp_det for the next peak
			#endif

			if(RRint>0) {
				rpind_processed=rpeak_postprocessing();
				if (rpind_processed > YFILT_LEN )
					fprintf(frpk,"%d\t%.2f\n",rpind_processed,last_rp_value);	/* control printing */
				}
			num_samp++;
		}//end while for all samples

		fclose(frpk);

		fclose(instream);
		#if WRITE_SAMPLES
			fclose(fsamples);
		#endif

		time( &finish);	// measure elapsed time
		printf( "\nTotal processing time %6.0f seconds.\n", difftime(finish, start));

	} // end while for all input files

  } // end else open INI file

}//end main
