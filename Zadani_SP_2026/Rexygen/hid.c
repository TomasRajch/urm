/***************************************
*
* Rexlang HID example
* 
* This example is for 3Dconnexion SpaceMouse
* but it can work with joysticks 
* with up to 6 axis and 10 buttons
*
* Too modifi this file, you have to know 
* how the linux /dev/input/eventx driver
* works.
* 
* 
****************************************/   

// This header is from linux sources
#include "input-event-codes.h"

// The name of the file to open
string parameter(0) filename;


double output(0) X;
double output(1) Y;
double output(2) Z;
double output(3) RX;
double output(4) RY;
double output(5) RZ;

long output(6) BUTTON;
long button_state = 0;

long hidHandle=-1;
long init(void)
{
  // OpenDevice opens any file of filesystem as nonblocking.
  // Filename should be with full path.
  hidHandle = OpenDevice(filename);
  
  if (hidHandle < 0) {
  	Trace(1,"Unable to open HID device: " + filename);
  } else {
  	Trace(1,"Open HID device: " + filename);
  }
  return 0;
}

// converts 4 bytes to long
long bytes2long(long b0, long b1, long b2, long b3){
	return (b0 & 0xFF) 
		   | ((b1 & 0xFF) << 8)
   		   | ((b2 & 0xFF) << 16)
   		   | ((b3 & 0xFF) << 24);
   	//!!!!! for big-endian platform byte order must be reverted
	//return (b3 & 0xFF) | ((b2 & 0xFF) << 8) | ((b1 & 0xFF) << 16) | ((b0 & 0xFF) << 24);
}
// converts 8 bytes to large
double bytes2large(long b0, long b1, long b2, long b3,long b4, long b5, long b6, long b7){
	long low = (b0 & 0xFF) | ((b1 & 0xFF) << 8) | ((b2 & 0xFF) << 16) | ((b3 & 0xFF) << 24);
	long high = (b4 & 0xFF) | ((b5 & 0xFF) << 8) | ((b6 & 0xFF) << 16)| ((b7 & 0xFF) << 24);
   	//!!!!! for big-endian platform byte order must be reverted
	//long high = (b3 & 0xFF) | ((b2 & 0xFF) << 8) | ((b1 & 0xFF) << 16) | ((b0 & 0xFF) << 24);
	//long low = (b7 & 0xFF) | ((b6 & 0xFF) << 8) | ((b5 & 0xFF) << 16)| ((b4 & 0xFF) << 24);
	return (double)low + 65536.0*65536.0*(double)high;
}

long main(void)
{
  long buffer[24];
  long l = 1;
  double seconds;
  long seconds;
  long useconds;
  long code;
  long type;
  long value;
  buffer[0]=0; //just to suppress not initialized warning
  
  if( hidHandle >=0) {
  	    // while some event in buffer
		while(l > 0){
			l = Read(hidHandle,buffer, 24);
			// if something has been read
			if (l > 0) {
	  			if (l == 16) {
					// response is 16 bytes long (e.g. for 32bits platform)
		  			// time of the event
		  			seconds = bytes2long(buffer[0],buffer[1],buffer[2],buffer[3]);
		  		    useconds = bytes2long(buffer[4],buffer[5],buffer[6],buffer[7]);
		  			// event code
		  			code = bytes2long(buffer[8],buffer[9],0,0);
			  		// event type 
			  		type = bytes2long(buffer[10],buffer[11],0,0);
		  		    // value
		  		    value = bytes2long(buffer[12],buffer[13],buffer[14],buffer[15]);
    		  	} else if(l==24) {
		  		    // response is 24 bytes long (e.g. for 64bits platform)
		  			// time of the event
			  		//??? depend on usage of timestamp, it is possible ignore highest part of int64 
		  			seconds = bytes2long(buffer[0],buffer[1],buffer[2],buffer[3]);
		  		    useconds = bytes2long(buffer[8],buffer[9],buffer[10],buffer[11]);
		  			//seconds = bytes2large(buffer[0],buffer[1],buffer[2],buffer[3],buffer[4],buffer[5],buffer[6],buffer[7]);
		  		    //useconds = bytes2large(buffer[8],buffer[9],buffer[10],buffer[11],buffer[12],buffer[13],buffer[14],buffer[15]);
		  			// event code
		  			code = bytes2long(buffer[16],buffer[17],0,0);
			  		// event type 
			  		type = bytes2long(buffer[18],buffer[19],0,0);
		  		    // value
		  		    value = bytes2long(buffer[20],buffer[21],buffer[22],buffer[23]);
	  			} else {
			  		Trace(1, "Wrong response from HID device");
		  			continue;
	  			}	  		    
   		  		// uncomment this to trace all events to log
	  		    //Trace(1, double2str(seconds) + "." + double2str(useconds) + " ev_code: " + long2str(code) + " ev_type: " + long2str(type) + " value: " + long2str(value));
    		  		
	  		    // EV_ABS code is absolute value of axis, like joystick 
	  		    if (code == EV_ABS) {
	  		    	switch(type) {
    		  			case  ABS_X : X = value;
		  		    	break;
    		  			
    		  			case  ABS_Y : Y = value;
		  		    	break;
	    		  			
    		  			case  ABS_Z : Z = value;
		  		    	break;
	    		  			
    		  			case  ABS_RX : RX = value;
		  		    	break;
	    		  			
		  	  			case  ABS_RY : RY = value;
		  	  			break;
		  	  			
		  		    	case  ABS_RZ : RZ = value;
    		  			break;
		  		    	
		  		    	default: break;			
	  		    	}
   		  		}
	  		    // EV_KEY code is for button actions
   		  		// Space mause hase only 2 buttons
	  		    if (code == EV_KEY) {
  		    		if (type >= BTN_0 && type <= BTN_9) {
	    		  		if( value == 1) {
	  		    			button_state |= (1 << (type - BTN_0)); 
	    		  		} else {
	  		    			button_state &= ~(1 << (type - BTN_0));
	    		  		}
  		    		}
    		  	}		  		        
			}
		}
		// update button output
		BUTTON = button_state;
	}
    
  return 0;
}



long exit(void)
{
	Close(hidHandle);
  return 0;
}