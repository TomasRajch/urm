//assigning inputs to variables, these variables are READ-ONLY
bool input(0) TRG;
string input(1) filename; 
//add inputs as needed

//assigning variables to outputs, these variables are WRITE-ONLY
double output(0) Q1;
double output(1) Q2;
double output(2) Q3;
double output(3) Q4;
double output(4) Q5;
double output(5) Q6;
double output(6) Q7;
long output(7) count;
long output(8) DONE;

long handle, len, space;
int i;
string buf[500];
double Q[8];

//the init procedure is executed once when the REXLANG function block initializes
long init(void)
{
	i = 0;
	return 0;
}

//the main procedure is executed repeatedly (once in each sampling period)
long main(void)
{	
	if(DONE){
		DONE=0;
	}
	
	if(TRG){
		handle = OpenFile("/trajectories/"+filename+".txt");
		buf = "";
		len = ReadLine(handle,buf);
		for(i; i<8; i++){
			space = strfind(buf," ");
			Q[i] = str2double(strsub(buf,0,space));
			buf = strsub(buf,space+1,strlen(buf)-space-1);
		}
		count = Q[0];
		Q1 = Q[1];
		Q2 = Q[2];
		Q3 = Q[3];
		Q4 = Q[4];
		Q5 = Q[5];
		Q6 = Q[6];
		Q7 = Q[7];
		Close(handle);
		i = 0;
		
		//SetExt("task_axes.Bradavka.RM_Feed1:Filename", "/rex/data/trajectories/"+filename+".txt");
		DONE = 1;

	}
	
	return 0;
}

//the exit procedure is executed once when the task is correctly terminated
// (system shutdown, downloading new control algorithm, etc.)
long exit(void)
{
	/* PUT YOUR CODE HERE */
	return 0;
}
