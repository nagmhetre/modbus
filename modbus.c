
#include <machine.h>
#include <stdint.h>
#include "math.h"
#include "iodefine.h"
#include "typedefine.h"
#include "CG_userdefine.h"
#include "sci_cfg.h"												
#include "sci_cfg_usb.h"
#include "iic_eeprom_cfg.h"
#include "ModBus.h"

unsigned int temp;
unsigned int start_addrL,start_addrH;
unsigned char m,n;
unsigned int add_rx_5;
unsigned int add_rx_3;

//void calibrationVAF(void);
/*----------------------------------------Initialize MODBUS------------------------------------------*/
void ModbusInit(void)
{
	unsigned char cnt;	
	serial_port_ISR();			//PN
	serial_port_ISR_usb();
	for (cnt = 0; cnt < BUF_SIZE; cnt++)
	{
		Rx_Query[cnt] = 0; 			// initilise the array of rx buffer
	}	
	
	swap_byte = 0; 			//	default swap byte value
	DEVICE_ADDR = 0x01; 		//	default
	rx_cnt = 0;
	tx_cnt = 0;		
    	POLYNOMIAL = 0xA001;	// for calculating crc	
	rx_offset = 0;
	
	mod_bit3.boot_access = 0; // initially at main
	mod_bit3.switch_to_bootloader = 0; // initially at main

	mod_bit1.Func04_flag = 0;		// when function code is 4
	mod_bit1.Func03_flag = 0;		// when function code is 3
	mod_bit1.Func16_flag = 0;		// when function code is 16
    	mod_bit1.addrerror_flag=0;		// for address error exception for read and write
	mod_bit1.no_of_pts_err_flag=0;			// 
	mod_bit1.Invalid_Data_flag=0;			// flag for data valid data values
	mod_bit1.Fun_code_err_flag = 0;		// flag for function code other than 3,4,16
	mod_bit1.tx_complete=0;			
	mod_bit1.rx_err_flag=0;				// 
	
	mod_bit3.Modbus_1timeout =0;			// if timeout delay between characters is grater than 1.5 char delay then set
	mod_bit3.Modbus_2timein=0;			// delay between characters is between 1.5 to 3.5 char delay
	mod_bit3.Modbus_2timeout=0;			// delay time 3.5 char delay elapsed							// if query in time= 1
	rx_cnt_modbus = 0;					
	
	usb_bit1.usb_Func04_flag = 0;
	usb_bit1.usb_Func03_flag = 0;
	usb_bit1.usb_Func16_flag = 0;
    	usb_bit1.usb_addrerror_flag=0;
	usb_bit1.usb_no_of_pts_err_flag=0;
	usb_bit1.usb_Invalid_Data_flag=0;
	usb_bit1.usb_Fun_code_err_flag = 0;
	usb_bit1.usb_tx_complete=0;
	usb_bit1.usb_rx_err_flag= 0;
	
	mod_bit3.usb_1timeout = 0;        //usb flags
	mod_bit3.usb_2timein= 0;
	mod_bit3.usb_2timeout= 0;	
	rx_cnt_usb = 0;	
	
	serial_no_unlock_flag = 0;
	bank_delay_chng_flag = 0;
}

/*------------------------------------------------------------------------------------------------------*/
//    Description : initilisation of modbus process include checking device address,function code,
//                  read or write data  
/*-------------------------------------------------------------------------------------------------------*/
void ModbusProcess(void)
{
	// code for simple modbus
	//tx_comp_disable();
	//tx_comp_disable_usb();	

	//============== Reception error occur ===============
	if(mod_bit1.rx_err_flag == 1)					// set by mcu when framing error or baud rate mismatch
	{
		mod_bit1.rx_err_flag = 0;
		reset_mod(); 								//reset modbus flags & init SCI
	}
	if(usb_bit1.usb_rx_err_flag == 1)
	{
		usb_bit1.usb_rx_err_flag = 0;
		reset_usb(); 								//reset USB flags & init SCI		
	}
	//====================================================		
	if(mod_bit3.Modbus_2timeout == 1)  //MODBUS
	{
		/**********************************************************************************************
		when query is received from modbus rx_offset and tx_offset is set to 0. When query is received from usb rx_offset and tx_offset
		is assigned to 50 and 110 respectively.
		**********************************************************************************************/
		rx_offset=0;					// offset size 50 bytes
		tx_offset=0;					// offset size 110 bytes	max 80 bytes can be sent
		rx_cnt=rx_cnt_modbus;		
		mod_bit3.Modbus_2timeout = 0;
		mod_bit3.Modbus_2timein = 0;
		valid_value=0;
		
		/**********************************************************************************************
		Rx query is received irrespective to device address. When RX_query[0] matches with device
		address then function returns a response. 
		**********************************************************************************************/
		
		if(Rx_Query[0] == DEVICE_ADDR)   				// Device address = 0x01
		{
			crc =0xFFFF;

			for(loop_cnt=0;loop_cnt<(rx_cnt-2);loop_cnt++)		
			{
				crc = crc ^ Rx_Query[loop_cnt];

				for(bit_cnt=0; bit_cnt < 8; bit_cnt++)
				{
					lsbcrc = (unsigned char)(crc & 0x0001);	
					crc = crc >> 1;
					if(lsbcrc)
					{
						crc = crc ^ POLYNOMIAL;
					}
				}
			}
			c_Lbyte =(unsigned char)(crc & 0x00FF);	
			c_Hbyte =(unsigned char)((crc & 0xFF00)/256);	     	
			
			/**********************************************************************************************
			Flags and corresponding description
			mod_bit1.Func04_flag - read data from 3X
			mod_bit1.Func03_flag - read data from 4X
			mod_bit1.Func16_flag - write data to 4X
			**********************************************************************************************/
			if(( c_Lbyte ==  Rx_Query[rx_cnt-2]) && (c_Hbyte ==  Rx_Query[rx_cnt-1]))  //crc check if matched then enter
			{
				if(Rx_Query[1] == 0x11)                  //function code 17 ,3x register 
				{					
					send_read11X(buffer_4X[ACTUAL_VERSION_NO],buffer_4X[ORDERING_CODE]);
				}				
				else if(Rx_Query[1] == 0x04)                   //function code 04 ,3x register 
				{
					mod_bit1.Func04_flag = 1;
					check_start_address();
				}
				else if(Rx_Query[1] == 0x03)              //function code 03 ,4x register 
				{
					mod_bit1.Func03_flag = 1;					 
					check_start_address();
				} 
				else if(Rx_Query[1] == 0x10)          //function code 16 ,4x register write
				{
					mod_bit1.Func16_flag = 1;
					check_start_address();
				}
				else          						//illegal function code
				{
					mod_bit1.Fun_code_err_flag = 1;
					Error_No = 01;
					send_exception();       		//if wrong function code 
				}
			}
			else
			{
				RESET_Modbus();                		//modbus does not respond if crc is wrong	
			}
		}
		else
		{
			RESET_Modbus();           					//After time-out do not give any response
		}
	}
	if(mod_bit3.usb_2timeout == 1)  //USB
	{
		rx_offset=50;
		tx_offset=110;		
		rx_cnt=rx_cnt_usb;     //assigning value of rx_cnt		
		mod_bit3.usb_2timeout = 0;
		mod_bit3.usb_2timein = 0;
		valid_value=0;
		if(Rx_Query[0+rx_offset] == DEVICE_ADDR )   // Device address as per modbus 0x01 05.01.18b ssk
		{
			crc =0xFFFF;

			for(loop_cnt=0;loop_cnt<(rx_cnt-2);loop_cnt++)
			{
				crc = crc ^ Rx_Query[loop_cnt+rx_offset];

				for(bit_cnt=0; bit_cnt < 8; bit_cnt++)
				{
					lsbcrc = (unsigned char)(crc & 0x0001);	
					crc = crc >> 1;
					if(lsbcrc)
					{
						crc = crc ^ POLYNOMIAL;
					}
				}
			}
			c_Lbyte =(unsigned char)(crc & 0x00FF);	
			c_Hbyte =(unsigned char)((crc & 0xFF00)/256);	     	

			if(( c_Lbyte ==  Rx_Query[rx_cnt+rx_offset-2]) && (c_Hbyte ==  Rx_Query[rx_cnt+rx_offset-1]))  //crc check if matched then enter
			{
				if(Rx_Query[1+rx_offset] == 0x11)                  //function code 17 ,3x register 
				{					
					send_read11X(buffer_4X[ACTUAL_VERSION_NO],buffer_4X[ORDERING_CODE]);
				}								
				else if(Rx_Query[1+rx_offset] == 0x04)                   //function code 04 ,3x register 
				{
					usb_bit1.usb_Func04_flag = 1;					
					check_start_address_usb();
				}
				else if(Rx_Query[1+rx_offset] == 0x03)              //function code 03 ,4x register 
				{
					usb_bit1.usb_Func03_flag = 1;					
					check_start_address_usb();
				} 
				else if(Rx_Query[1+rx_offset] == 0x10)          //function code 16 ,4x register 
				{
					usb_bit1.usb_Func16_flag = 1;					
					check_start_address_usb();
				}
				else          						//illegal function code
				{
					usb_bit1.usb_Fun_code_err_flag = 1;
					Error_No = 01;
					send_exception();       		//if wrong function code 
				}
			}
			else
			{
				RESET_Modbus();                		//modbus does not respond if crc is wrong	
			}
		}
		else
		{
			RESET_Modbus();           					//After time-out do not give any response
		}		
	}	
}
/*-------------------------------------------------------------------------------------------------------
     Description : initilisation of reset the mosbus  
-------------------------------------------------------------------------------------------------------*/
void RESET_Modbus(void)
{ 		
	rx_cnt = 0;
	tx_cnt = 0;		
    POLYNOMIAL = 0xA001;
	
	if(rx_offset == 0)
	{
		reset_mod(); //reset modbus flags & init SCI		
	}
	if(rx_offset == 50)
	{
		reset_usb();  //reset USB flags & init SCI	
	}	
}

void reset_mod(void)
{
	mod_bit1.Func04_flag = 0;
	mod_bit1.Func03_flag = 0;
	mod_bit1.Func16_flag = 0;
	mod_bit1.addrerror_flag=0;
	mod_bit1.no_of_pts_err_flag=0;
	mod_bit1.Invalid_Data_flag=0;
	mod_bit1.Fun_code_err_flag = 0;
	mod_bit1.tx_complete=0;
	
	mod_bit3.Modbus_1timeout =0;
	mod_bit3.Modbus_2timein=0;
	mod_bit3.Modbus_2timeout=0;
	
	rx_cnt_modbus = 0;
        SCI_Init(); //initialize UART     
        startreceive(); // start receive function
}

void reset_usb(void)
{
	usb_bit1.usb_Func04_flag = 0;
	usb_bit1.usb_Func03_flag = 0;
	usb_bit1.usb_Func16_flag = 0;
	usb_bit1.usb_addrerror_flag=0;
	usb_bit1.usb_no_of_pts_err_flag=0;
	usb_bit1.usb_Invalid_Data_flag=0;
	usb_bit1.usb_Fun_code_err_flag = 0;
	usb_bit1.usb_tx_complete=0;		
	
	mod_bit3.usb_1timeout =0;        //usb flags
	mod_bit3.usb_2timein=0;
	mod_bit3.usb_2timeout=0;
	
	rx_cnt_usb = 0;
   	SCI_Init_usb();
   	startreceive_usb();
}

/*-------------------------------------------------------------------------------------------------------
      Description : Checking device address if ok then go othervise reset  
-------------------------------------------------------------------------------------------------------*/

void check_start_address(void)       // start address
{  		
	mod_bit1.addrerror_flag = 1;  
	add_rx_5 = (unsigned int)(Rx_Query[5+rx_offset]);
	add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]);
	
	if((Rx_Query[1+rx_offset]==0x04) && ((Rx_Query[2+rx_offset]<=0x03) ||  (Rx_Query[2+rx_offset]==0x02))) // Check for 3x registers // SSK 23.11.16 0X22
  	{		
		if(Rx_Query[2+rx_offset] <= 0x02)	//check for measurement of 3X registers 			// SSK 23.11.16 0X22
		{
			add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+ Rx_Query[2+rx_offset]*256);			// hi btyte addr
			add_rx_5=add_rx_3+(unsigned int)((Rx_Query[5+rx_offset]));		
			if(add_rx_5<=max_3X_para)
			{
				nop();
				if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
			  	{				
			  		mod_bit1.addrerror_flag=0;				
			  	}				
			}	
		}
//		else if((Rx_Query[2+rx_offset] == 0x04) && (add_rx_3 <= 0x60))	//check for long buffers maximum 48 long buffers are mapped
		else if((Rx_Query[2+rx_offset] == 0x03) && (add_rx_3 <= 0x60))	//check for long buffers maximum 48 long buffers are mapped		SSK 23.11.16
		{
			nop();
			if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
		  	{				
		  		mod_bit1.addrerror_flag=0;				
			}			
		}			
  	}
	
	// read 4X registers
	
 	else if(((Rx_Query[1+rx_offset]==0x03) || (Rx_Query[1+rx_offset]==0x10)) &&  ((Rx_Query[2+rx_offset] <= 0x01) || (Rx_Query[2+rx_offset] == 0x02)))	// ssk increased 4X register limit 23.8.16 // SSK 23.11.16 0X22
  	{		
  		nop();
//		add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]);
		add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+(Rx_Query[2+rx_offset])*256);			// hi btyte addr ssk added 23.8.16
		add_rx_5=add_rx_3+(unsigned int)(Rx_Query[5+rx_offset]);
		if(Rx_Query[2+rx_offset] <= 0x01) 					// ssk increased 4X register limit 23.8.16
  		{				
	  		if((add_rx_5) <= max_4X_para)					// read upto 150 set up parameters //0x67
	  		{
		  		if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// read 20 parameters at a time
		  		{
		  			mod_bit1.addrerror_flag=0;
		  		}
	  		}
  		}		
  		else if(Rx_Query[2+rx_offset] == 0x02)	// read upto 20 registers for user assignable // SSK 23.11.16 0X22
  		{		
//  			if(add_rx_5 <= 0x0014)
			if(add_rx_5 <= 0x0214)		// SSK 23.11.16 0X22
	  		{			  		
		  		mod_bit1.addrerror_flag=0;	
				nop();
	  		}
  		}
	
  	}	  	
	else if((Rx_Query[1+rx_offset]==0x03) && (Rx_Query[2+rx_offset]<=07))// Check for 4x registers Measurement parameters //3X parametrs in lumel in 4X
	{   		
		if(Rx_Query[2+rx_offset] >= 0x03 && Rx_Query[2+rx_offset] <= 05)	//check for measurement of 3X registers
		{
			add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+ Rx_Query[2+rx_offset]*256);			// hi btyte addr
			add_rx_5=add_rx_3+(unsigned int)((Rx_Query[5+rx_offset]));		
			if(add_rx_5<=0x0730)
			{
				nop();
				if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
			  	{				
			  		mod_bit1.addrerror_flag=0;				
			  	}				
			}	
		}
		else if((Rx_Query[2+rx_offset] == 0x07) && (add_rx_3 <= 0x60))	//check for long buffers maximum 48 long buffers are mapped
		{
			nop();
			if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
		  	{				
		  		mod_bit1.addrerror_flag=0;				
			}			
		}			
  	}
  	if(mod_bit1.addrerror_flag==0)										
	{		
		mod_bit1.addrerror_flag=1;
	
		if((Rx_Query[3+rx_offset]%2) == 0)   // start address low byte check should be in multiples of 2
		{
			mod_bit1.addrerror_flag =0;
		}
		else if((Rx_Query[1+rx_offset]==0x10)&&(Rx_Query[2+rx_offset]==0x02)&&(Rx_Query[3+rx_offset]<=0x13)) // for user assignable single register writing is allowed // SSK 23.11.16 0X22
		{
			mod_bit1.addrerror_flag =0;
		}	
	}   
	
	if(mod_bit1.addrerror_flag == 1)
	{
		Error_No = 0x02;				
		send_exception();		
	}
	else
	{
	 	check_no_of_pts();		 	             
	}	
}

void check_start_address_usb(void)       // start address
{  	
	usb_bit1.usb_addrerror_flag = 1;  				
	add_rx_5 = (unsigned int)(Rx_Query[5+rx_offset]);
	add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]);
	
	if((Rx_Query[1+rx_offset]==0x04) && (Rx_Query[2+rx_offset]<=0x04)) // Check for 3x registers
  	{									// add to low addr
		if(Rx_Query[2+rx_offset] <= 0x02)	//check for measurement of 3X registers
		{
			add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+ Rx_Query[2+rx_offset]*256);			// hi btyte addr
			add_rx_5=add_rx_3+(unsigned int)((Rx_Query[5+rx_offset]));		
			if(add_rx_5<=max_3X_para)
			{
				nop();
				if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
			  	{				
			  		usb_bit1.usb_addrerror_flag=0;				
			  	}				
			}	
		}
		else if((Rx_Query[2+rx_offset] == 0x03) && (add_rx_3 <= 0x60))	//check for long buffers maximum 48 long buffers are mapped
		{
			nop();
			if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
		  	{				
		  		usb_bit1.usb_addrerror_flag=0;				
			}			
		}			
  	}
 	else if(((Rx_Query[1+rx_offset]==0x03) || (Rx_Query[1+rx_offset]==0x10)) &&  ((Rx_Query[2+rx_offset] <= 0x01) || (Rx_Query[2+rx_offset] == 0x02)))	// ssk increased 4X register limit 23.8.16 // SSK 23.11.16 0X22
  	{		
  		nop();
//		add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]);
		add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+(Rx_Query[2+rx_offset])*256);			// hi btyte addr ssk added 23.8.16		
		add_rx_5=add_rx_3+(unsigned int)(Rx_Query[5+rx_offset]);
		if(Rx_Query[2+rx_offset] <=0x01) 					//set up parameters <= 01   (greater than 250 float )		// Check for 4x Setup read / write registers
  		{				
	  		if((add_rx_5) <= max_4X_para)					// read upto 150 set up parameters //0x67
	  		{
		  		if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// read 20 parameters at a time
		  		{
		  			usb_bit1.usb_addrerror_flag=0;
		  		}
	  		}
  		}		
  		else if(Rx_Query[2+rx_offset] == 0x02)	// read upto 20 registers for user assignable // SSK 23.11.16 0X22
  		{		
  			if(add_rx_5 <= 0x0014)
	  		{			  		
		  		usb_bit1.usb_addrerror_flag=0;			  		
	  		}
  		}
	
  	}	  	
	else if((Rx_Query[1+rx_offset]==0x03) && (Rx_Query[2+rx_offset]<=07))// Check for 4x registers Measurement parameters //3X parametrs in lumel in 4X
	{   		
		if(Rx_Query[2+rx_offset] >= 0x03 && Rx_Query[2+rx_offset] <= 05)	//check for measurement of 3X registers
		{
			add_rx_3 = (unsigned int)(Rx_Query[3+rx_offset]+ Rx_Query[2+rx_offset]*256);			// hi btyte addr
			add_rx_5=add_rx_3+(unsigned int)((Rx_Query[5+rx_offset]));		
			if(add_rx_5<=0x0730)
			{
				nop();
				if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
			  	{				
			  		usb_bit1.usb_addrerror_flag=0;				
			  	}				
			}	
		}
		else if((Rx_Query[2+rx_offset] == 0x07) && (add_rx_3 <= 0x60))	//check for long buffers maximum 48 long buffers are mapped
		{
			nop();
			if(Rx_Query[5+rx_offset]<=rd_3x_4x_limit)	// should not cross more than 20 parameters
		  	{				
		  		usb_bit1.usb_addrerror_flag=0;				
			}			
		}			
  	}
  	if(usb_bit1.usb_addrerror_flag==0)										
	{		
		usb_bit1.usb_addrerror_flag=1;
	
		if((Rx_Query[3+rx_offset]%2) == 0)   // start address low byte check should be in multiples of 2
		{
			usb_bit1.usb_addrerror_flag =0;
		}
		else if((Rx_Query[1+rx_offset]==0x10)&&(Rx_Query[2+rx_offset]==0x02)&&(Rx_Query[3+rx_offset]<=0x13)) // for user assignable single register writing is allowed
		{
			usb_bit1.usb_addrerror_flag =0;
		}	
	}   
	
	if(usb_bit1.usb_addrerror_flag == 1)
	{
		Error_No = 0x02;				
		send_exception();		
	}
	else
	{
	 	check_no_of_pts();		 	             
	}		
}
/*-------------------------------------------------------------------------------------------------------
 	Description : Check number of resistors read/write is available or not 
-------------------------------------------------------------------------------------------------------*/
void check_no_of_pts(void)                    // no of registers which are available
{
	if(Rx_Query[4+rx_offset] == 0x00) 
	{ 
		if(rx_offset == 0)//MODBUS
		{
			mod_bit1.no_of_pts_err_flag = 1;	
			
			if((Rx_Query[5+rx_offset]%2) == 0)   // start address low byte check should be in multiples of 2
			{
				mod_bit1.no_of_pts_err_flag =0;
			}
			
			if(mod_bit1.no_of_pts_err_flag)
			{
				Error_No = 03;
				send_exception();				// if address is not 
			}
			else
			{   
				if(mod_bit1.Func16_flag)
				{
					Valid_data();
				}
				else
				{
				    decide_response();
				} 
			}
		}
		else if(rx_offset == 50)  //USB
		{
			usb_bit1.usb_no_of_pts_err_flag = 1;	
		
			if((Rx_Query[5+rx_offset]%2) == 0)   // start address low byte check should be in multiples of 2
			{
				usb_bit1.usb_no_of_pts_err_flag =0;
			}
			
			if(mod_bit1.no_of_pts_err_flag)
			{
				Error_No = 03;
				send_exception();
			}
			else
			{   
				if(usb_bit1.usb_Func16_flag)
				{
					Valid_data();
				}
				else
				{
				    decide_response();
				} 
			}
		}
	}	
}

/*-------------------------------valid data verify---------------------------*/

void Valid_data(void)
{
   if(Rx_Query[5+rx_offset]/2 == Rx_Query[6+rx_offset]/4)		// check $$$$$
   {
   	  	byte_cnt = Rx_Query[6+rx_offset];
   }
   else
   {    
	   if(rx_offset == 0)  //MODBUS
	   {
		   mod_bit1.Invalid_Data_flag = 1;
	   }
	   else if(rx_offset == 50)//USB
	   {
		   usb_bit1.usb_Invalid_Data_flag = 1;
	   }   	    
   	   Error_No = 03;		
   }
   decide_response();				
}

/*-------------------------------------------------------------------------------------------------------
 	Description : response is decide data is read or write if any error reset modbus   
-------------------------------------------------------------------------------------------------------*/

void decide_response(void)
{
	if(rx_offset == 0)  //MODBUS
	{
		/****************************************************************************************************
		even if any one of mod_bit1.addrerror_flag, mod_bit1.no_of_pts_err_flag ,  mod_bit1.Fun_code_err_flag or mod_bit1.Invalid_Data_flag
		is set, code send exception.
		****************************************************************************************************/
		if(mod_bit1.addrerror_flag || mod_bit1.no_of_pts_err_flag || mod_bit1.Fun_code_err_flag || mod_bit1.Invalid_Data_flag)
		{
			send_exception();
		}
		/****************************************************************************************************
		if address is valid and mod_bit1.Func04_flag is set. Then send_read4X() is called.
		****************************************************************************************************/
		else if(mod_bit1.Func04_flag || mod_bit1.Func03_flag)
		{		
			ok_flag = 1;						// added by ssk
			send_read4X();
		}	
		/****************************************************************************************************
		when flag mod_bit1.Func16_flag is set send_wrie4X() is called to write set up data to 4X register 
		****************************************************************************************************/
		else if(mod_bit1.Func16_flag)
		{
			ok_flag = 1;						// added by ssk
			send_write4X();
		}
	}
	else if(rx_offset == 50)//USB
	{
		if(usb_bit1.usb_addrerror_flag || usb_bit1.usb_no_of_pts_err_flag || usb_bit1.usb_Fun_code_err_flag || usb_bit1.usb_Invalid_Data_flag)
		{
			send_exception();
		}
		else if(usb_bit1.usb_Func04_flag || usb_bit1.usb_Func03_flag)
		{		
			ok_flag = 1;						// added by ssk
			send_read4X();
			nop();
		}	
		else if(usb_bit1.usb_Func16_flag)
		{		
			ok_flag = 1;						// added by ssk
			send_write4X();
		}	
	}	
}
/*-------------------------------------------------------------------------------------------------------
 	Description : Read status and  sends response
-------------------------------------------------------------------------------------------------------*/
void send_read4X(void)
{		
	unsigned char p;
	
    	Tx_Response[0+tx_offset] = Rx_Query[0+rx_offset];      // device address
	Tx_Response[1+tx_offset] = Rx_Query[1+rx_offset];  // function code
	
	if(rx_offset == 0)  								//MODBUS
	{
		if(mod_bit1.Func16_flag == 0)
	    	{
		    	byte_cnt = Rx_Query[5+rx_offset]*2; 			// byte count = no of registers x 2 ( as one parameter is equal to 2 registers 
		    	Tx_Response[2+tx_offset] = byte_cnt;		// fill tx response with no of bytes 
		    	tx_cnt = 0;
			
		        if(mod_bit1.Func03_flag)
			{
				/****************************************************************************************************
				In this function pointer is assigned to fetch data from starting point. The starting point of data is decided by query.
				****************************************************************************************************/
				if(Rx_Query[2+rx_offset]==0x02)				// SSK 23.11.16 0X22
				{	
					pntr_mod=(unsigned char*)(&user_map[(Rx_Query[3+rx_offset]/2)]);				
					nop();
				}
				else if(Rx_Query[2+rx_offset] ==0x00 || Rx_Query[2+rx_offset] == 0x01)	//this condition only corresponds to reading of setup parameters 4x  0x01 or condition added by ssk
				{					
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128);
					pntr_mod = (unsigned char*)(&buffer_4X[temp]);
					nop();
				}
				else if(Rx_Query[2+rx_offset]>=0x03 && Rx_Query[2+rx_offset]<=0x05)			// read lumel in 3X lumel parameters measurement 
				{					
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128)-(128*0x03);
					pntr_mod = (unsigned char*)(&buffer_3X[temp]);					
				}
				else if((Rx_Query[2+rx_offset] == 0x07)&&(Rx_Query[3+rx_offset] <= 0x60))			// read 3x long
				{
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128)-(128*0x07);
					pntr_mod = (unsigned char*)(&buffer_3XA_long[temp]);					
				}			
			}
			else
			{
				//function 4 flag
				if((Rx_Query[2+rx_offset] == 0x03)&&((Rx_Query[3+rx_offset]+Rx_Query[5+rx_offset]) <= 0x60) )
				{
					pntr_mod = (unsigned char*)(&buffer_3XA_long[(Rx_Query[3+rx_offset]/2)]);				
					nop();
				}
				else
				{
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128);
					pntr_mod = (unsigned char*)(&buffer_3X[temp]);
					nop();
				}		
			}			
			read_data_for_transmit();	    	
	    	} 
	}
	else if(rx_offset == 50)  								//USB
	{
		if(usb_bit1.usb_Func16_flag == 0)
	    	{
		    	byte_cnt = Rx_Query[5+rx_offset]*2; 			// byte count = no of registers x 2 ( as one parameter is equal to 2 registers 
		    	Tx_Response[2+tx_offset] = byte_cnt;		// fill tx response with no of bytes 
		    	tx_cnt = 0;
			
		        if(usb_bit1.usb_Func03_flag)
			{
				/****************************************************************************************************
				In this function pointer is assigned to fetch data from starting point. The starting point of data is decided by query.
				****************************************************************************************************/
				if(Rx_Query[2+rx_offset]==0x02)				// SSK 23.11.16 0X22
				{	
					pntr_mod=(unsigned char*)(&user_map[(Rx_Query[3+rx_offset]/2)]);				
				}
				else if(Rx_Query[2+rx_offset] ==0x00 || Rx_Query[2+rx_offset] ==0x01)	//this condition only corresponds to reading of setup parameters 4x  , 0x01 or condition added by ssk
				{					
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128);
					pntr_mod = (unsigned char*)(&buffer_4X[temp]);
					nop();
				}
				else if(Rx_Query[2+rx_offset]>=0x03 && Rx_Query[2+rx_offset]<=0x05)			// read lumel in 3X lumel parameters measurement 
				{					
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128)-(128*0x03);
					pntr_mod = (unsigned char*)(&buffer_3X[temp]);					
				}
				else if((Rx_Query[2+rx_offset] == 0x07)&&(Rx_Query[3+rx_offset] <= 0x60))			// read 3x long
				{
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128)-(128*0x07);
					pntr_mod = (unsigned char*)(&buffer_3XA_long[temp]);	
					nop();
				}				
			}
			else
			{
				//function 4 flag
				if((Rx_Query[2+rx_offset] == 0x03)&&((Rx_Query[3+rx_offset]+Rx_Query[5+rx_offset]) <= 0x60) )
				{
					pntr_mod = (unsigned char*)(&buffer_3XA_long[(Rx_Query[3+rx_offset]/2)]);				
					nop();
				}				
				else
				{
					temp=(Rx_Query[3+rx_offset]/2) + (Rx_Query[2+rx_offset]*128);
					pntr_mod = (unsigned char*)(&buffer_3X[temp]);			
				}		
			}			
			read_data_for_transmit();	    	
	    	} 
	}

	crc = 0xFFFF;

	for(p=0; p <(tx_cnt-2);p++)
	{	
	    crc = crc ^ Tx_Response[p+tx_offset];
	    
		for(bit_cnt=0; bit_cnt < 8; bit_cnt++)
		{
			lsbcrc =(unsigned char)(crc & 0x0001);	
			crc = crc >> 1;
			if(lsbcrc)
		    	{
	 			crc = crc ^ POLYNOMIAL;	     
	 		}     
		}	   	   
	}

	c_Lbyte=(unsigned char)(crc & 0x00FF);	
	c_Hbyte=(unsigned char)((crc & 0xFF00)/256);
	      
	Tx_Response[tx_cnt+tx_offset-2] = c_Lbyte;
	Tx_Response[tx_cnt+tx_offset-1] = c_Hbyte;
//	LED2 = 0;
	TRANSMIT_Response(); 		      
}
	
void read_data_for_transmit(void)
{
	/****************************************************************************************************
	In this function, actual data is transfered to tx_query in order to send a response. 
	****************************************************************************************************/
	
	for (m=0,n=3; m < (byte_cnt/4); m++,n=n+4)
	{
		if((Rx_Query[2+rx_offset]==0x02)&&(Rx_Query[1+rx_offset]==0x03))
		{	
			Tx_Response[n+tx_offset] = *(pntr_mod+1);				 
			Tx_Response[n+tx_offset+1] = *(pntr_mod);				
			Tx_Response[n+tx_offset+2] = *(pntr_mod+3);					 
			Tx_Response[n+tx_offset+3] = *(pntr_mod+2);			
			pntr_mod = (pntr_mod+4);			
		}			
		else if(((Rx_Query[2+rx_offset]==0x02) && (Rx_Query[1+rx_offset]==0x04)) || ((Rx_Query[2+rx_offset]==0x05) && (Rx_Query[1+rx_offset]==0x03)))		// SSK 23.11.16 0X22
		{		
			pntr_mod=(unsigned char*)&user_map[0];				
		
			start_addrL = *(pntr_mod+Rx_Query[3+rx_offset]+(m*2));
			start_addrH = *(pntr_mod+Rx_Query[3+rx_offset]+(m*2)+1);

			if((start_addrH == 0x02) || (start_addrH == 0x07))
			{
				pntr_mod=(unsigned char*)&buffer_3XA_long[0];					
			}
			else if(start_addrH == 0x01)
			{
				pntr_mod=(unsigned char*)&buffer_3X[128];
			}
			else
			{	
	   			pntr_mod=(unsigned char*)&buffer_3X[0];				
			}						
		    	pntr_mod = (start_addrL*2) + pntr_mod;
			
			if(swap_byte == 0)
			{				
				Tx_Response[n+tx_offset] = *(pntr_mod+3);				 
				Tx_Response[n+1+tx_offset] = *(pntr_mod+2);				 
				Tx_Response[n+2+tx_offset] = *(pntr_mod+1);					 
				Tx_Response[n+3+tx_offset] = *pntr_mod;
			}
			else if(swap_byte == 1)
			{
				Tx_Response[n+tx_offset] =*(pntr_mod+1);			 
				Tx_Response[n+1+tx_offset] =*pntr_mod; 				 
				Tx_Response[n+2+tx_offset] = *(pntr_mod+3);					 
				Tx_Response[n+3+tx_offset] = *(pntr_mod+2);
			}
			
		}
		else
		{
			// in pfc only this part of code used insted upper one to send data
			if(swap_byte == 0)
			{
				Tx_Response[n+tx_offset] = *(pntr_mod+3);
				Tx_Response[n+1+tx_offset] = *(pntr_mod+2);		 
				Tx_Response[n+2+tx_offset] = *(pntr_mod+1);			 
				Tx_Response[n+3+tx_offset] = *pntr_mod;
			}
			else if(swap_byte == 1)
			{
				Tx_Response[n+tx_offset] = *(pntr_mod+1);			 
				Tx_Response[n+1+tx_offset] = *pntr_mod;			 
				Tx_Response[n+2+tx_offset] = *(pntr_mod+3);					 
				Tx_Response[n+3+tx_offset] = *(pntr_mod+2);
			}
			pntr_mod=(pntr_mod+4);	
		}	
	}
	
    	tx_cnt = byte_cnt + 5;		// device address(1) + number of bytes)(1) + function code(1) + crc (2)
}
/*---------------------------EXCEPTION--------------------------------------*/

void send_exception(void)
{
	unsigned char y;
	Tx_Response[0+tx_offset] = Rx_Query[0+rx_offset];    // device address
	Tx_Response[1+tx_offset] = Rx_Query[1+rx_offset] | 0x80;  // function code ored with 80h
	Tx_Response[2+tx_offset] = Error_No;
    	crc=0xFFFF;
	tx_cnt = 5;
	
	for(y=0; y <(tx_cnt-2);y++)
	{	
	    crc = crc ^ Tx_Response[y+tx_offset];
	    
		for(bit_cnt=0; bit_cnt < 8; bit_cnt++)
		{
		    lsbcrc = (unsigned char)(crc & 0x0001);	
			crc = crc >> 1;
			if(lsbcrc)
		    {
	 			crc = crc ^ POLYNOMIAL;	     
	 		}     
		}	   	   
	}
	c_Lbyte=(unsigned char)(crc & 0x00FF);	
	c_Hbyte=(unsigned char)((crc & 0xFF00)/256);

	Tx_Response[tx_cnt+tx_offset-2] = c_Lbyte;
	Tx_Response[tx_cnt+tx_offset-1] = c_Hbyte;

	TRANSMIT_Response();    
}
/***************************************************************************/
void ModBus_ChkPwd_adv ( void )
{	
	if(Pwd_access_adv && P_value > 0 && P_value <= 9999)		//AB 5/12/13
	{
		valid_value = 1;
		setup_para.passwrd1 = 1;
		buffer_4X[102] = 0;		//Password is protected
		Pwd_access_adv = 0;	 		
		if(P_value == master_pwd_adv)
		{
				
		}
		else
		{				
			master_pwd_adv = (unsigned int)(P_value);	
		}
	}
	else if(P_value == master_pwd_adv || P_value == MASTERKEY) 
	{
		valid_value = 1;	  		//valid_val = 1 -> valid data value
		buffer_4X[102] = 1;		//Password is unprotected
		Pwd_access_adv = 1;	 		
	}	
	else if(P_value == 0)
	{
		if(Pwd_access_adv)
		{
			valid_value = 1;	  		//valid_val = 1 -> valid data value
			buffer_4X[102] = 1;		//Password is unprotected
			Pwd_access_adv = 1;			
			setup_para.passwrd1 = 1;
			master_pwd_adv = 0;
		}
		else 
		{
			valid_value = 3;
		}
	}
	else 
	{
		valid_value = 3;
	}
}
//======================================================
void ModBus_ChkPwd ( void )
{	
	if(Pwd_access == 1 && P_value > 0 && P_value <= 9999)		//AB 5/12/13
	{
		valid_value = 1;
		setup_para.passwrd = 1;
		buffer_4X[35] = 0;		//Password is protected
		Pwd_access = 0;	
		if(P_value == master_pwd) 
		{
			 			
		}
		else
		{				 
			master_pwd = (unsigned int)(P_value);	
		}
	}
	else if(P_value == master_pwd || P_value == MASTERKEY)
	{
		valid_value = 1;	  		//valid_val = 1 -> valid data value
		buffer_4X[35] = 1;		//Password is unprotected
		Pwd_access = 1;	 		
	}
	else if(P_value == 0)
	{
		if(Pwd_access)
		{
			valid_value = 1;	  		//valid_val = 1 -> valid data value
			buffer_4X[35] = 1;		//Password is unprotected
			Pwd_access = 1;		
			setup_para.passwrd = 1;
			master_pwd = 0;
		}
		else 
		{
			valid_value = 3;
		}
	}
	else 
	{
		valid_value = 3;
	}
}
/***************************************************************************************************/
unsigned char validate_date ( float Mod_val )
{
	unsigned int tempyear;
	unsigned char returnval=0;

	if ( rtc_data[4] == 1 || rtc_data[4] == 3 || rtc_data[4] == 5 || rtc_data[4] == 7 || rtc_data[4] == 8 || rtc_data[4] == 10 || rtc_data[4] == 12)
	{
		if ( Mod_val >=1 && Mod_val <= 31)
		{
			returnval = 1;
		}
		else
		{
			returnval = 0;
		}
	}
	else if ( rtc_data[4] == 4 || rtc_data[4] == 6 || rtc_data[4] == 9 || rtc_data[4] == 11 )
	{
		if ( Mod_val >=1 && Mod_val <= 30)
		{
			returnval = 1;
		}
		else
		{
			returnval = 0;
		}
	}	
	else if ( rtc_data[4] == 2 ) 
	{	
		tempyear = rtc_data[5] % 4;
		if ( tempyear == 0)
		{
			if (Mod_val >=1 && Mod_val <= 29)
			{
				returnval = 1;
			}
			else
			{
				returnval = 0;
			}			
		}
		else
		{
			if (Mod_val >=1 && Mod_val <= 28)
			{
				returnval = 1;
			}
			else
			{
				returnval = 0;
			}
		}		
	}
	return returnval;
}
/*******************************************************************************************/
unsigned char validate_month ( float Mod_val )
{
	unsigned int tempyear;
	unsigned char returnval=0;
	
	if (Mod_val >=1 &&  Mod_val <= 12 )
	{
		if ( Mod_val == 1 || Mod_val == 3 || Mod_val == 5 || Mod_val == 7 || Mod_val == 8 || Mod_val == 10 || Mod_val == 12)
		{
			if ( rtc_data[3] >=1 && rtc_data[3] <= 31)
			{
				returnval = 1;
			}
			else
			{
				returnval = 0;
			}
		}
		else if ( Mod_val == 4 || Mod_val == 6 || Mod_val == 9 || Mod_val == 11 )
		{
			if ( rtc_data[3] >=1 && rtc_data[3] <= 30)
			{
				returnval = 1;
			}
			else
			{
				returnval = 0;
			}
		}	
		else if ( Mod_val == 2 ) 
		{	
			tempyear = rtc_data[5] % 4;
			if ( tempyear == 0)
			{
				if (rtc_data[3] >=1 && rtc_data[3] <= 29)
				{
					returnval = 1;
				}
				else
				{
					returnval = 0;
				}			
			}
			else
			{
				if (rtc_data[3] >=1 && rtc_data[3] <= 28)
				{
					returnval = 1;
				}
				else
				{
					returnval = 0;
				}
			}		
		}	
	}
	else
	{
		returnval = 0;
	}
	return returnval;
}
/*********************************************************************/
unsigned char validate_year ( float Mod_val )
{
	unsigned int tempyear;
	unsigned char returnval=0;
	
	if (Mod_val >=15 &&  Mod_val <= 99 )
	{
		if ( rtc_data[4] == 2 ) 
		{	
			tempyear = (unsigned int ) Mod_val % 4;
			
			if ( tempyear == 0)
			{
				if (rtc_data[3] >=1 && rtc_data[3] <= 29)
				{
					returnval = 1;
				}
				else
				{
					returnval = 0;
				}			
			}
			else
			{
				if (rtc_data[3] >=1 && rtc_data[3] <= 28)
				{
					returnval = 1;
				}
				else
				{
					returnval = 0;
				}
			}		
		}
		else 
		{
			returnval = 1;
		}
	}
	else 
	{
		returnval = 0;
	}	
	return returnval;	
}
/*******************************************************************************************/
unsigned char check_negative ( float tempfloat )
{
	if ( tempfloat < 0 ) return 1;
	else return 0;
}
/*****************************************************************************************/
unsigned char check_fractional  ( float tempfloat)
{
	unsigned long temp_longval=0;
	float tempfloat_val;
		
	tempfloat_val = fabs (tempfloat);
	temp_longval = (unsigned long ) tempfloat_val;
	tempfloat_val = (float ) temp_longval;
	tempfloat_val = tempfloat - tempfloat_val; 
	if ( tempfloat_val != 0.0 ) return 1;
	else return 0;
}
/*-------------------------------------------------WRITE 4X Parameter---------------------------------------*/
void send_write4X(void)
{	
	unsigned int temp_mod_val,modbus_para_hex;
	unsigned char Iterator_4X;
	float P_value_abs;
	
	Check_parameter();
	valid_value = 3;
	if((Pwd_access_adv==1) && (Rx_Query[2]==0x02))
	{
		valid_value = 1;
	}
	else
	{
		 if((((Pwd_access==1) || (Rx_Query[2]==00 && Rx_Query[3]== 0x46))) || ((Rx_Query[2]==00 && Rx_Query[3]== 0x00)) || (calibration_flag == 1))		// original
//		 if((((Pwd_access==1) || (Rx_Query[2+rx_offset]==00 && Rx_Query[3+rx_offset]== 0x46))) || ((Rx_Query[2+rx_offset]==00 && Rx_Query[3+rx_offset]== 0x00)) || (calibration_flag == 1))		// original
//		 if((((Pwd_access==1) || (Rx_Query[2+rx_offset]==00 && Rx_Query[3+rx_offset]== 0x46))) || (calibration_flag == 1))
		{ 
			modbus_para_hex = Rx_Query[(3+rx_offset)]+Rx_Query[(2+rx_offset)]*256;
			switch(modbus_para_hex)
			{
				case 0x06: 	//sys nominal voltage						// SSK OK 12.10.15
				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if(P_value >= 50.0 && P_value <= 550.0)
						{
							if ( buffer_4X[3] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}					
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[3] = P_value;
							setup_para.syst_nom_volt=1;
							if(calibration_flag == 1)
							sysvoltage_flag = 1;    
						}
				break;			
			
				case 0x22:  					 //C.T Primary
				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
			 			if(P_value >= 1 && P_value <= 9999)
						{
							if ( buffer_4X[3] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}											
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[17] = P_value;
							setup_para.ct_primary=1;
						}
						else
						{
							valid_value = 3;
						}	
				break; 
					
				case 0x2a:   												//C.T secondary
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
			 			if ( P_value == 1 || P_value == 5 )
						{
							if ( buffer_4X[3] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}																	
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[21] = P_value;
							setup_para.ct_secondary=1;
						}
						else
						{
							valid_value = 3;
						}	
				break;	
				
				case 0x46:  	//Password
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
			 				ModBus_ChkPwd();	
							//following code is written for test purpose only
							// please write your own code for password checking						
			    		    break;
					    
    				case 0x58:	
							valid_value = 3;
				break;
					    
				case 0x60:		//serial no.							
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
							if(serial_no_unlock_flag == 0 && P_value == 1985) 
							{
								valid_value = 1;						
								serial_no_unlock_flag = 1;
							}
							else if(serial_no_unlock_flag == 1)
							{
								serial_no_unlock_flag = 0;							
								if(P_value > 0 && P_value <= 999999999) 
								{
									valid_value = 1;
									buffer_4X[48]= P_value;
									setup_para.serial_number =1;
								}
								else
								{
									valid_value = 3;
								}
							}
							else 
							{
								valid_value = 3;
							}
					break;	
					
					
				case 0x86:	//end 
						if ( buffer_4X[BANK_VALUE_MODE] == 1 ) break;		// auto then invalid value
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
						if ( P_value >= 1 && P_value <= buffer_4X[MAXIMUM_BANK_COUNT] )			// SSK 31/07 check in modbus end stop
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[END_STOP_ADDR] = (P_value);		
							setup_para.end_stop_modbus=1;
						}
						else
						{
							valid_value = 3;							
						}
				break;
				
				case 0x88:	// power 1 for control series
				
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 2 ) break;
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 1)
						{
							valid_value = 1;
							if(P_value != buffer_4X[68])
							{
								buffer_4X[68] = (P_value);		
								setup_para.step_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x8E:								//bank 1 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 )
						{							
							valid_value = 1;	  				//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[71])
							{								
								buffer_4X[71] = (P_value);		
								setup_para.bank_1_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}			
				break;
				
				case 0x90:		//bank 2 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 1)
						{
							valid_value = 1;
							if(P_value != buffer_4X[72])
							{
								buffer_4X[72] = (P_value);		
								setup_para.bank_2_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x92:	//bank 3 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 2)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[73] )
							{
								buffer_4X[73] = (P_value);		
								setup_para.bank_3_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x94: //bank 4 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 3)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[74])
							{
								buffer_4X[74] = (P_value);		
								setup_para.bank_4_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x96:	//bank 5 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 4)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[75])
							{
								buffer_4X[75] = (P_value);		
								setup_para.bank_5_kvar=1;
							}
							
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x98:	//bank 6 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 5)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[76])
							{
								buffer_4X[76] = (P_value);		
								setup_para.bank_6_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x9A:	//bank 7 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 6)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[77])
							{							
								buffer_4X[77] = (P_value);		
								setup_para.bank_7_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x9C:	//bank 8 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 7)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[78])
							{
								buffer_4X[78] = (P_value);		
								setup_para.bank_8_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0x9E:	//bank 9 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 8)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[79])
							{
								buffer_4X[79] = (P_value);		
								setup_para.bank_9_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0xA0:	//bank 10 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 9)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[80])
							{
								buffer_4X[80] = (P_value);		
								setup_para.bank_10_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
						
				case 0xA2: //bank 11 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 10)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[81])
							{
								buffer_4X[81] = (P_value);		
								setup_para.bank_11_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;
				
				case 0xA4:	//bank 12 kvar
						if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 3 ) break;				
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
						temp_mod = P_value*10;						
						remainder_p = (( unsigned int ) temp_mod ) % 5;
						temp_mod = ( unsigned int ) (P_value*10);
						temp_mod = temp_mod - P_value*10;								
						if (P_value >= 1 && P_value <= 255 &&  remainder_p == 0 && temp_mod == 0 && buffer_4X[67] > 11)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							if(P_value != buffer_4X[82])
							{
								buffer_4X[82] = (P_value);		
								setup_para.bank_12_kvar=1;
							}
						}
						else
						{
							valid_value = 3;
						}	
				break;			
				case 0xC2: //autoinit enable/disable
						if( P_value == 0 ||P_value == 1)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[97] = (P_value);		
							setup_para.autoinit_enable=1;
						}
						else
						{
							valid_value = 3;								
						}			
				break;
				case 0x126: 	// bank value mode				
						if( P_value == 1 || P_value == 2 || P_value == 3 )
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[BANK_VALUE_MODE] = (P_value);		
							setup_para.bankvalue_mode=1;
						}
						else
						{
							valid_value = 3;								
						}			
				break;
				case 0x12c: 	// system type mode				
						if( P_value == 0 ||P_value == 1)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[SYS_TYPE_MODE] = (P_value);		
							setup_para.autosystype=1;
						}
						else
						{
							valid_value = 3;								
						}			
				break;				
				default:
						valid_value = 3;
				break;
			
			}			
		}
		if((((Pwd_access_adv==1 && valid_value == 3) || (Rx_Query[2+rx_offset]==00 && Rx_Query[3+rx_offset]== 0xCC))) || ((Rx_Query[2+rx_offset]==00 && Rx_Query[3+rx_offset]== 0x00)) || (calibration_flag == 1))	// added if else on 5.4.16 also added rx_offset to Rx_Query array
//		if((((Pwd_access_adv==1 && valid_value == 3) || (Rx_Query[2]==00 && Rx_Query[3]== 0xCC))) || ((Rx_Query[2]==00 && Rx_Query[3]== 0x00)) || (calibration_flag == 1))	// original
		{ 
			modbus_para_hex = Rx_Query[(3+rx_offset)]+Rx_Query[(2+rx_offset)]*256;
			switch(modbus_para_hex)
			{
				case 0x00: 			// For Calibration
							decide_cal_step();
		        	break;
									
				case 0x02:			// Demand Period
						if(P_value == 8 || P_value == 15 || P_value == 20 || P_value == 30)
						{
							buffer_4X[1]=P_value;
							valid_value = 1;	//valid data
							setup_para.demand_integration_time=1;
						}						
				break;
						
				case 0x04: 	//Energy on modbus	
						if(P_value == 1 || P_value ==2  || P_value == 3 )
						{
							buffer_4X[2]=P_value;
							update_4_X.energy_factor_change=1;
							valid_value = 1;	//valid data
							setup_para.energy_display_on_modbus=1;
						}					
				break;					
				
			 	case 0x08: 									//sys nominal current	SSK OK 12.10.15	
			 			valid_value = 3;						
	/*					
						if(P_value <= 255)
						{
						if(P_value!=buffer_4X[4])
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[4] = P_value;
							setup_para.syst_nom_current=1;
							if(calibration_flag == 1) 
							syscurrent_flag = 1;
						}
						}

						else
						{
							valid_value = 3;
						}	
	*/				
			 	break;	
				case 0x0A: 								//system type SSK OK 12.10.15	
					        if(P_value == 0 || P_value == 1 )
						{
							if ( buffer_4X[5] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}																							
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[5] =P_value;
							setup_para.syst_type=1;
						}					
			 	break;
				
				case 0x0C:	//RTC format			SSK OK 12.10.15	 UNUSED
							valid_value = 3;
	/*					
			 			if(P_value == 24 || P_value==12 )
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[6] = P_value;
							setup_para.rtc_format=1;
						}
						else
						{
							valid_value = 3;
						}	
	*/					
			 	break;
					
				case 0x0E:							//Reset parameters SSK OK 12.10.15	
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
						if((P_value <= 8 ) || ( P_value >= 10 && P_value <= 34))
						{
							if ( P_value >= 11 && P_value <= 22 )
							{
								if ( P_value <= buffer_4X[67] + 10 )
								{
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[7] = P_value;
									reset_parameters_user_1.reset_master=1;								
				 				}
								else
								{
									valid_value = 3;
								}								
							}
							else if ( P_value >= 23 && P_value <= 34 ) 
							{
								if ( P_value <= buffer_4X[67] + 22 )
								{
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[7] = P_value;
									reset_parameters_user_1.reset_master=1;								
								}
								else
								{
									valid_value = 3;
								}								
							}
							else if ( P_value  == 0)	// NONE
							{
								valid_value = 3;	  		// ssk check $$$$
							}
							else
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[7] = (unsigned char) (P_value-1);
								reset_parameters_user_1.reset_master=1;								
							}
						}
						else
						{
							valid_value = 3;
						}
			 	 break;
				
				case 0x10: //RTC day
						valid_value = 3;						
	/*
						if ( rtc_detect_flag == 0) valid_value = 3;
						else 
						{
							if(P_value > 0 &&  P_value <= 7)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[8] = P_value;
								setup_para.rtc_day=1;
							}
							else
							{
								valid_value = 3;
							}	
						}
	*/					
			 	 break;
				
				
				case 0x12:  //RS485 setup
				
			 	        if(P_value >= 0 && P_value <= 19)
					{
							if((P_value-(unsigned char)P_value) == 0)
							{
								valid_value = 1;
								modbus_setup =(unsigned char)P_value;						
								buffer_4X[9] = P_value;							
								valid_value=1;
								change_uart_setting_flag = 1;
								setup_para.rs485_code=1;				
							}
							else
							{
								valid_value = 3;
							}
					}
					else
					{
					    valid_value = 3;
					}
			 	break;

				case 0x14:	//device address
				
			 	        	if(P_value >= 1 && P_value <= 247)
						{
							if((P_value-(unsigned char)P_value) == 0)
							{
								valid_value = 1;						
								buffer_4X[10] =(unsigned char)(P_value);
								setup_para.node_address=1;						
							}
							else
							{
								valid_value = 3;
							}
						}
						else
						{
						    valid_value = 3;
						}
			 	break;
				
				case 0x16:	//RTC minute
						if ( rtc_detect_flag == 0) valid_value = 3;
						else
						{
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0					
							if(P_value < 60)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[11] = P_value;
								setup_para.rtc_minute=1;
							}
							else
							{
								valid_value = 3;
							}	
						}
				break;
				
				case 0x18:  				//rtc hour
						if ( rtc_detect_flag == 0) valid_value = 3;
						else 
						{
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0												
							if(P_value < 24)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[12] = P_value;
								setup_para.rtc_hour=1;
							}
							else
							{
								valid_value = 3;
							}	
						}
				break;	
				
				case 0x1A:	//rtc date
							if ( rtc_detect_flag == 0) valid_value = 3;	
							else
							{
								if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
								if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0													
								temp_4x = validate_date (P_value);
								if ( temp_4x == 0 )
								{
									valid_value = 3;
								}
								else
								{
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[13] = P_value;
									setup_para.rtc_date=1;
								}
							}
				break;
				
				case 0x1C:	//rtc month
							if ( rtc_detect_flag == 0) valid_value = 3;
							else
							{							
								if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
								if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0													
								temp_4x = validate_month (P_value);
								if ( temp_4x == 0 )
								{
									valid_value = 3;
								}
								else
								{				
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[14] = P_value;
									setup_para.rtc_month=1;								
								}
							}
				break;
				
				case 0x1E://rtc year
							if ( rtc_detect_flag == 0) valid_value = 3;	
							else
							{
								if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
								if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0					
								temp_4x = validate_year (P_value);
								if ( temp_4x == 0 )
								{
									valid_value = 3;
								}
								else
								{	
									if(P_value >=15 && P_value <= 99 )
									{
										valid_value = 1;	  		//valid_value = 1 -> valid data value
										buffer_4X[15] = P_value;
										setup_para.rtc_year=1;								
									}
									else
									{
										valid_value = 3;
									}									
								}
							}
				break;
				
				case 0x20:  		 //P.T Primary	
						valid_value = 3;	
	/*					
			 			if(P_value >499 && P_value<25000)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[16] = P_value;
							update_4_X.change_CT_PT = 1;
							setup_para.pt_primary=1;
						}
						else
						{
							valid_value = 3;
						}	
	*/					
			 	break;		
				
						
				case 0x24:						//sys power   
			 					valid_value = 2;	
				break;
						
				case 0x26:	//Energy digit reset count
			 			if(P_value == 7 || P_value == 8 || P_value == 9)
						{
							if ( buffer_4X[19] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}																	
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[19] = P_value;
							update_4_X.change_energy_digit_count=1;
							setup_para.enrgy_digit_reset_cnt=1;
						}
						else
						{
							valid_value = 3;
						}	
			 	break;  
						
				case 0x28:						//Swap byte
			 			if(P_value == 0 || P_value == 1)
						{
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[20] = (unsigned char)(P_value);
							setup_para.reg_order=1;				//swap byte
							swap_byte = (unsigned char)(P_value);
						}
						else
						{
							valid_value = 3;
						}	
			 	break;			
				
				case 0x2a:   //C.T secondary
			 			if ( P_value == 1 || P_value == 5 )
						{
							if ( buffer_4X[5] != P_value )
							{
								update_4_X.change_CT_PT = 1;					
							}																													
							valid_value = 1;	  		//valid_value = 1 -> valid data value
							buffer_4X[21] = P_value;
							setup_para.ct_secondary=1;
						}
						else
						{
							valid_value = 3;
						}	
			 	break;		
				
				case 0x2c: 							//P.T secondary
						valid_value = 3;
	/*						
				 	        if(P_value <= 1000)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[22] = P_value;
								update_4_X.change_CT_PT = 1;
								setup_para.pt_secondary=1;
							}
							else
							{
								valid_value = 3;
							}	
	*/					
			 	break;			
						
				case 0x2E:									//feature for editing
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0												
				         		if ( P_value == 3 ) valid_value=3;
							else
							{
								if(P_value >= 0 && P_value <= 10) 
								{
									if((P_value)-(unsigned int)(P_value) == 0)	//no must be an integer
									{
										valid_value = 1;	  		//valid_value = 1 -> valid data value
										buffer_4X[23] = (unsigned char)(P_value);
										fault_number_modbus = (unsigned char)buffer_4X[23];										
										for(i_mod = 0;i_mod<7;i_mod++)
										{
											buffer_4X[24+i_mod] = buffer_setpoints[(7*fault_number_modbus)+i_mod];
										}	
									}
								}
							}
			 	break;		
				
				case 0x30:							//enable/diable feature						
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0																
							fault_number_modbus=(unsigned char)buffer_4X[23];								
							if ( fault_number_modbus != 2 )
							{
								valid_value=3;
							}				
							else
							{
								if(P_value==0 || P_value==1)
								{
									valid_value = 1;	
									buffer_4X[24] = P_value;
									buffer_setpoints[(7*fault_number_modbus)] = (unsigned char)(P_value);
									if ( fault_number_modbus == 2 )
									{
										buffer_setpoints[(7*(fault_number_modbus+1))] = (unsigned int)(P_value);
									}
									setup_para.buffer_setpnt_update=1;
									fault_para_modbus=0;
								}
								else
								{
									valid_value = 3;	  		
								}
							}
			 	break;     		
						
				case 0x32:								//trip setpoint 
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0				
							fault_number_modbus=(unsigned char)buffer_4X[23];	
							
							if ( fault_number_modbus == 3 )
							{
								valid_value=3;
							}
							else						
							{
									switch(fault_number_modbus)
									{
										case 0:// uv
											upper_limit_mod =90 ;
											lower_limit_mod =75 ;
											break;
										case 1:// ov
											upper_limit_mod =115 ;
											lower_limit_mod =105 ;
											break;
										case 2:// uf
											upper_limit_mod =10 ;
											lower_limit_mod =2 ;
											break;
										case 3:// unused
											upper_limit_mod =10 ;
											lower_limit_mod =2 ;
											break;
										case 4:// ul
											upper_limit_mod =3 ;
											lower_limit_mod =1 ;
											break;
										case 5:// ol
											upper_limit_mod =120 ;
											lower_limit_mod =60 ;
											break;
										case 6:// vthd
											upper_limit_mod =25 ;
											lower_limit_mod =1 ;
											break;
										case 7:// ithd
											upper_limit_mod =99 ;
											lower_limit_mod =1 ;
											break;								
										default:
											upper_limit_mod =100 ;
											break;							
									}
									if((fault_number_modbus <= 7) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
									{
										valid_value=1;
										buffer_4X[25] = (unsigned int)(P_value);
										fault_para_modbus=1;
										buffer_setpoints[(7*fault_number_modbus)+1] = (unsigned int)(P_value);
										if ( fault_number_modbus == 2 )
										{
											buffer_setpoints[(7*(fault_number_modbus+1))+1] = (unsigned int)(P_value);
										}
										setup_para.buffer_setpnt_update=1;
									}
									else
									{
										valid_value = 3;	
									}
							}
				break;
				
				case 0x34:
							valid_value = 3;					//trip delay
	/*
							fault_number_modbus=(unsigned char)buffer_4X[23];
							switch(fault_number_modbus)
							{
								case 0://OV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 1://UV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 2://OF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 3://UF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 4://Ph.f
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 5://Ph.Un
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;									
								default:
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;							
							}
							if((fault_number_modbus < 9) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
							{
								valid_value=1;
								buffer_4X[26] = P_value;
								buffer_setpoints[(7*fault_number_modbus)+2] = P_value;
								setup_para.buffer_setpnt_update=1;
								fault_para_modbus=2;
							}*/						
				break;		
				
				case 0x36:	//hysterisis
							valid_value = 3;					

							/*
							fault_number_modbus=(unsigned char)buffer_4X[23];
	//						if ( fault_number_modbus != 6 && fault_number_modbus != 7 ) valid_value=3;						
							else
							{
								switch(fault_number_modbus)
								{
									case 0://uV
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 1://oV
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 2://uF
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 3://oF
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 4://ul  
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 5://ol
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;									
									case 6://vthd
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 7://ithd
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;
									case 8://temp
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;																	
									case 9://obc
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;																	
									case 10://ubc
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;																									
									default:
										upper_limit_mod =100 ;
										lower_limit_mod =0 ;
										break;							
								}
								if((fault_number_modbus < 9) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
								{
									valid_value=1;
									buffer_4X[27] = P_value;
									buffer_setpoints[(7*fault_number_modbus)+3] = P_value;
									if ( fault_number_modbus == 2 )
									{
										buffer_setpoints[(7*(fault_number_modbus+1))+3] = P_value;
									}
									setup_para.buffer_setpnt_update=1;
									fault_para_modbus=3;
								}
							}
						*/						
				break;   
							
				case 0x38:	//bank action
						valid_value=3;
	/*					
							fault_number_modbus=(unsigned char)buffer_4X[23];
							switch(fault_number_modbus)
							{
								case 0://OV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 1://UV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 2://OF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 3://UF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 4://Ph.f
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 5://Ph.Un
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;									
								default:
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								
							}
							if((fault_number_modbus < 9) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
							{
								valid_value=1;
								buffer_4X[28] = P_value;
								buffer_setpoints[(7*fault_number_modbus)+4] = P_value;
								setup_para.buffer_setpnt_update=1;
								fault_para_modbus=4;
							}
							*/
			 	break;  
				
				case 0x3A:		//display
			
								valid_value=3;
	/*							
								fault_number_modbus=(unsigned char)buffer_4X[23];
							switch(fault_number_modbus)
							{
								case 0://OV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 1://UV
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 2://OF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 3://UF
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 4://Ph.f
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								case 5://Ph.Un
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;									
								default:
									upper_limit_mod =100 ;
									lower_limit_mod =0 ;
									break;
								
							}
							if((fault_number_modbus < 9) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
							{
								valid_value=1;
								buffer_4X[29] = P_value;
								buffer_setpoints[(7*fault_number_modbus)+5] = P_value;
								setup_para.buffer_setpnt_update=1;
								fault_para_modbus=5;
							}
	*/						
			 	break;  
				 	       			
				case 0x3C:	//relay assignment
				  			fault_number_modbus=(unsigned char)buffer_4X[23];
							switch(fault_number_modbus)
							{
								case 0:// uv
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 1:// ov
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 2:// 
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 3://UF
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 4:// ul
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 5:// ol
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 6:// vthd
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 7:// ithd
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;								
								case 8:// temp
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 9:// obc
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;
								case 10:// ubc
									upper_limit_mod =1 ;
									lower_limit_mod =0 ;
									break;								
								default:
									upper_limit_mod =1;
									lower_limit_mod =0 ;
									break;							
							}
							
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    							
							
							if((fault_number_modbus <= 10) && (P_value >= lower_limit_mod && P_value <= upper_limit_mod)) 
							{
								valid_value=1;
								buffer_4X[30] = P_value;
								buffer_setpoints[(7*fault_number_modbus)+6] = P_value;
								if ( fault_number_modbus == 2 )
								{
									buffer_setpoints[(7*(fault_number_modbus+1))+6] = P_value;
								}							
								fault_para_modbus=6;
								setup_para.buffer_setpnt_update=1;
							}
							else
							{
								valid_value=3;
							}
				break;			

				case 0x3E:			//relay 1 trip/buzzer
							valid_value = 3;	
	/*			
				  			if(P_value <= 1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[31] = P_value;
								setup_para.relay1_trip_buzz=1;
							}
							else
							{
								valid_value = 3;
							}	
	*/						
				break;	
				
				case 0x40: //relay 2 trip/buzzer
				
						valid_value = 3;
	/*					
				  			if(P_value <= 1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[32] = P_value;
								setup_para.relay2_trip_buzz=1;
							}
							else
							{
								valid_value = 3;
							}	
	*/						
				break;
				
				case 0x42: //relay status
							valid_value = 3;
	/*						
				  			if(P_value <= 1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[33] = P_value;
								setup_para.relay1_trip_ener=1;
							}
							else
							{
								valid_value = 3;
							}							
	*/						
				break;
				
				case 0x44: 							//relay status
							valid_value = 3;
	/*						
				  			if(P_value <= 1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[34] = P_value;
								setup_para.relay2_trip_ener=1;
							}
							else
							{
								valid_value = 3;
							}	
	*/						
			    break;				
			    		
			    case 0x48:	//phase I shifting
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    
							if(P_value>= 0  && P_value<3)
							{
								if ( buffer_4X[36] != P_value )
								{
									update_4_X.change_CT_PT = 1;					
								}																																				
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[36] = P_value;
	//							buffer_4X[36] = (float)((char)(P_value));
								setup_para.phasei=1;
							}
							else
							{
								valid_value = 3;							
							}
			        break;
							
				case 0x4A:	//phase voltage
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
							if(P_value >= 0  && P_value <=11)
							{
								if ( buffer_4X[37] != P_value )
								{
									update_4_X.change_CT_PT = 1;					
								}							
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[37] = P_value;
								setup_para.phasev=1;
							}
							else
							{
								valid_value = 3;
							}
				break; 
						
			 	case 0x4C:		//auto scroll enable/disable
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
							if(P_value <=1 && P_value >= 0)
							{
								valid_value = 1;
								buffer_4X[38] = P_value;
								setup_para.autoscroll=1;
							}
							else
							{
								valid_value = 3;
							}
				break;
					
				case 0x4E: //noise cutoff
							valid_value = 3;
	/*						
							if(P_value<=10)
							{
								valid_value = 1;
								buffer_4X[39] = P_value;
								setup_para.noise_cutoff=1;
							}
							else
							{
								valid_value = 3;
							}
	*/						
				break;
				
			 	case 0x50:	//enery updation rate
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
							if(P_value >= 1 && P_value <= 60)
							{
								valid_value = 1;
								buffer_4X[40] = (unsigned char)(P_value);
								setup_para.enrgy_updation_rate=1;
							}
							else
							{
								valid_value = 3;
							}
				break;				
				
				case 0x52:	//factory reset
							if(P_value == 100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[41] = 0;
								setup_para.factory_reset=1;
							}
							else
							{
								valid_value = 3;							
							}
				break;				
				
				case 0x54:	//backlite on/off
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
							if(P_value == 1 || P_value == 0)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[42] = P_value;
								setup_para.backlite=1;
							}
							else
							{
								valid_value = 3;
							}	
				break;
						
				case 0x56:	//impulse modbus
							if(P_value<=3)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[43] = (unsigned char)(P_value);		
								setup_para.impulse_modbus=1;
							}
							else
							{
								valid_value = 3;							
							}	
				break; 		       
				
				case 0x58:	//VA calculation method
							valid_value = 3;
	/*						
							if(P_value<=100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[44] = (unsigned char)(P_value);		
								setup_para.va_calculation_method=1;
							}
							else
							{
								valid_value = 3;
								
							}	
*/							
				break;
				
				case 0x5A:	//pulse divisr! 
							if(P_value== 0 && P_value  <= 2 )
							{
								buffer_4X[45] = (P_value);		
								valid_value=1;
								setup_para.impulse_rate = 1;
							}
							else
							{
								valid_value=3;
							}
				break;
				
				case 0x5C:	//Maximum switching value
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
							temp_mod_val = (unsigned int ) P_value % ( unsigned int ) step_size_actual ;
							if(P_value >= step_size_actual  &&  temp_mod_val == 0  && P_value <= total_bank_addition)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[46] = (P_value);		
								setup_para.max_switch_pwr=1;
							}
							else
							{
								valid_value = 3;							
							}	
				break;
				       
				case 0x5E:	//average method
							valid_value=3;
	/*						
							if(P_value<=100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[47] = (P_value);		
								setup_para.avg_time=1;
							}
							else
							{
								valid_value = 3;
								
							}	
	*/						
				break;									
				
				case 0x62:	//Model No.				

						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0
				
						if(serial_no_unlock_flag == 0 && P_value == 1985) 
						{
							valid_value = 1;						
							serial_no_unlock_flag = 1;
						}
						else if(serial_no_unlock_flag == 1)
						{
							serial_no_unlock_flag = 0;
							if( P_value == 201811 || P_value == 201821 )	// 11 - normal 21 - auto	
							{				
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[MODELNO_ADDR] = P_value-201800.0;
								setup_para.model_number=1;
							}
							else
							{
								 valid_value = 3;
							}
						}
						else 
						{
							valid_value = 3;
						}
				break;				
						
				case 0x64:	//Version no
							valid_value = 3;
				break;
					
				case 0x66:	//User-Assignable screen Enable / Disable
							valid_value = 3;
				break;
					
				case 0x68:	//User-Assignable screen 1 	
							valid_value = 3;	
	/*						
							if(P_value >= 2 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen1=1;
								buffer_4X[52] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;
				
				case 0x6A:	//User-Assignable screen 2 				
							valid_value = 3;	
	/*						
							if (( P_value >= 2) && ( P_value  < MAXMAINPARA ))	
							{
								valid_value = 1;
								setup_para.userscreen2=1;
								buffer_4X[53] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;
				
				case 0x6C:	//User-Assignable screen 3 				
							valid_value = 3;	
	/*						
							if(P_value >= 2 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen3=1;
								buffer_4X[54] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;

				case 0x6E:	//User-Assignable screen 4 
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen4=1;
								buffer_4X[55] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;

				case 0x70:	//User-Assignable screen 5
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen5=1;
								buffer_4X[56] = (P_value);									
							}
							else valid_value = 3;							
	*/						
				break;
				case 0x72:	//User-Assigna	ble screen 6 				       
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen6=1;
								buffer_4X[57] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;				
				case 0x74:	//User-Assignable screen 7 				
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen7=1;
								buffer_4X[58] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;
				case 0x76:	//User-Assignable screen 8 				
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen8=1;
								buffer_4X[59] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;									
				case 0x78:	//User-Assignable screen 9 
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen9=1;
								buffer_4X[60] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;
				case 0x7A:	//User-Assignable screen 10
							valid_value = 3;	
	/*						
							if(P_value== 1 && P_value  < MAXMAINPARA )
							{							
								valid_value = 1;
								setup_para.userscreen10=1;
								buffer_4X[61] = (P_value);									
							}
							else valid_value = 3;	
	*/						
				break;				
				case 0x7C://capacitor switch in time
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    											
				
							if(P_value>=10 && P_value <= 1800)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[62] = (P_value);		
								setup_para.switchin_time=1;
							}
							else
							{
								valid_value = 3;
								
							}	
				break;	
				case 0x7E:	//capacitor switch off time
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    															
							if(P_value>=10 && P_value<=1800)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[63] = (P_value);		
								setup_para.switchoff_time=1;
							}
							else
							{
								valid_value = 3;
								
							}	
				break;
				case 0x80:	//discharge time
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    															
							if(P_value>=60 && P_value<=1800)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[64] = (P_value);		
								setup_para.discharge_time=1;
							}
							else
							{
								valid_value = 3;
								
							}	
				break;
				case 0x82:	//controlling mode
							valid_value = 3;
	/*						
							if(P_value<=100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[65] = (P_value);		
								setup_para.controlling_mode=1;
							}
							else
							{
								valid_value = 3;
								
							}	
	*/						
				break;
				case 0x84:	//target pf setting from modbus				
							P_value_abs = fabs (P_value);
							if ( P_value_abs >= 0.8 && P_value_abs <= 1.0 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[66] = (P_value);		
								setup_para.target_pf_modbus=1;
							}
							else
							{
								valid_value = 3;
							}									
				break;			
				case 0x88:	//step size
							valid_value = 3;							
	/*						
							if(P_value<=100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[68] = (P_value);		
								setup_para.step_kvar=1;
							}
							else
							{
								valid_value = 3;							
							}	
	*/						
				break;
				case 0x8A:	//threshold
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    															
							if (P_value>=30 && P_value<=100)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[69] = (P_value);		
								setup_para.threshold=1;
							}
							else
							{
								valid_value = 3;							
							}	
				break;			
				case 0x8C:		//control series
							if ( buffer_4X[BANK_VALUE_MODE] == 1 || buffer_4X[BANK_VALUE_MODE] == 2 ) break;								
							if(P_value<=20)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[70] = (P_value);		
								setup_para.control_series_modbus=1;
							}
							else
							{
								valid_value = 3;							
							}
				break;
				case 0xA6: //manual mode enable disable
							valid_value = 3;
	/*						
						  	if ( P_value == 0 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[83] = (P_value);		
								setup_para.manual_mode_modbus=1;
							}
							else
							{
								valid_value = 3;							
							}	
	*/						
				break;		
				case 0xA8: 	//bank 1 status //auto/fixed/faulty
							valid_value = 3;							
/*							
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    															
							if(P_value>=1 && P_value<=3)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[84] = (P_value);		
								setup_para.bank_1_status=1;
							}
							else
							{
								valid_value = 3;
								
							}	
*/							
				break;
				case 0xAA: 	//bank 2 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[85] = (P_value);		
								setup_para.bank_2_status=1;
							}
							else
							{
								valid_value = 3;							
							}	
*/							
				break;		
				case 0xAC:  //bank 3 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 2)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[86] = (P_value);		
								setup_para.bank_3_status=1;
							}
							else
							{
								valid_value = 3;							
							}	
*/							
				break;		
				case 0xAE:  //bank 4 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 3)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[87] = (P_value);		
								setup_para.bank_4_status=1;
							}
							else
							{
								valid_value = 3;							
							}	
*/							
				break;		
				case 0xB0:	//bank 5 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 4)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[88] = (P_value);		
								setup_para.bank_5_status=1;
							}
							else
							{
								valid_value = 3;
								
							}	
*/							
				break;	
				case 0xB2: 	//bank 6 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 5)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[89] = (P_value);		
								setup_para.bank_6_status=1;
							}
							else
							{
								valid_value = 3;
								
							}	
*/							
				break;	
				case 0xB4:  //bank 7 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 6)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[90] = (P_value);		
								setup_para.bank_7_status=1;
							}
							else
							{
								valid_value = 3;								
							}	
*/							
				break;	
				case 0xB6: //bank 8 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 7)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[91] = (P_value);		
								setup_para.bank_8_status=1;
							}
							else
							{
								valid_value = 3;								
							}	
*/							
				break;	
				case 0xB8: 	//bank 9 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 8)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[92] = (P_value);		
								setup_para.bank_9_status=1;
							}
							else
							{
								valid_value = 3;								
							}	
*/							
				break;	
				case 0xBA:	//bank 10 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 9)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[93] = (P_value);		
								setup_para.bank_10_status=1;
							}
							else
							{
								valid_value = 3;								
							}	
*/							
				break;	
				case 0xBC: //bank 11 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 10)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[94] = (P_value);		
								setup_para.bank_11_status=1;
							}
							else
							{
								valid_value = 3;
							}	
*/							
				break;	
				case 0xBE: //bank 12 status //auto/fixed/faulty
							valid_value = 3;							
/*				
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<=3 && buffer_4X[67] > 11)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[95] = (P_value);		
								setup_para.bank_12_status=1;
							}
							else
							{
								valid_value = 3;
							}	
*/							
				break;	
				case 0xC0: //ctest enable disable
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if ( P_value == 0 || P_value == 1 )			
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[96] = (P_value);		
								setup_para.ctest=1;
							}
							else
							{
								valid_value = 3;
							}			
				break;	
				case 0xC2: //autoinit enable/disable
							valid_value = 3;
				/*						
							if(P_value<=3)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[97] = (P_value);		
								setup_para.autoinit_enable=1;
							}
							else
							{
								valid_value = 3;								
							}			
				*/						
				break;
				case 0xC4:  //cfault % for bank health		
							valid_value = 3;
	/*						
							if ( P_value >= 30 && P_value < 100 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[98] = (P_value);		
								setup_para.cfault=1;
							}
							else
							{
								valid_value = 3;							
							}			
	*/						
				break;
				case 0xC6: 	//switch_op_warning
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if ( P_value >= 10000 && P_value <= 255000 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[99] = (P_value);		
								setup_para.switch_op_warning=1;
							}
							else
							{
								valid_value = 3;								
							}			
				break;
				case 0xC8: 	//capacitor count
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if ( P_value >= 5 && P_value <= 9 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[100] = (P_value);		
								setup_para.testcap_count=1;
							}
							else
							{
								valid_value = 3;	
							}		
				break;
				case 0xCA: 	//contrast
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value>=1 && P_value<10 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[101] = (P_value);		
								setup_para.contrast=1;
							}
							else
							{
								valid_value = 3;							
							}		
				break;				
				case 0xCC: 	 // PASSWORD 2 ADDR
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							ModBus_ChkPwd_adv();						
				break;
				case 0xCE: 	 // FREQ ADDR
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if(P_value==50 || P_value == 60 )
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[103] = (P_value);		
								setup_para.syst_nom_freq=1;
							}
							else
							{
								valid_value = 3;								
							}
				break;
				case 0xD0:		//boot loader
							valid_value=3;	//PN 06/11
							if(P_value == 5050)
							{
								buffer_4X[104] = 1;
								mod_bit3.boot_access = 1;
								valid_value = 1;
							}
							else if(mod_bit3.boot_access == 1 && P_value == 1)
							{
								mod_bit3.switch_to_bootloader = 1;
								valid_value = 1;
							}
							else
							{
								mod_bit3.boot_access = 0;
								buffer_4X[104] = 0;
							}
				break;
				case 0xD2:	//battery low
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0								    																			
							if ( rtc_detect_flag == 0) valid_value = 3;
							else
							{
								if( P_value == 0.0 || P_value == 1.0)
								{
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[105] = (P_value);		
									setup_para.bat_low=1;
								}
								else
								{
									valid_value = 3;									
								}	
							}
				break;				
				case 0xD4: 	//DELAY BETWEEN TWO BANKS
							if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
							if(P_value == 1985)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								bank_delay_chng_flag = 1;
							}
							else if(bank_delay_chng_flag == 1)
							{
								bank_delay_chng_flag = 0;
								if ( P_value >= 1 && P_value <= 10000)
								{
									valid_value = 1;	  		//valid_value = 1 -> valid data value
									buffer_4X[106] = (P_value);		
									setup_para.bank_delay_ms=1;
								}
							}
							else
							{
								valid_value = 3;
							}							
				break;				
				case 0xD6: 	//0 - TEST - RUN VALUE ON DISPLAY OR 1 - C- FAULT VALUE						
							if(P_value == 19850 || P_value == 19851)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[107] = (P_value - 19850);		
								setup_para.disp_bank_val=1;
							}
							else
							{
								valid_value = 3;								
							}						
				break;
				case 0xD8: 	//bank_switch_addrs
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[108] = (P_value);		
								setup_para.bank_switch_addrs=1;
							}
							else
							{
								valid_value = 3;							
							}	
	*/						
				break;
				case 0xDA: 					// kw variation enable / disable
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[109] = (P_value);		
								setup_para.bank_switch_addrs=1;
							}
							else
							{
								valid_value = 3;
								
							}	
	*/						
				break;
				case 0xDC:  //power on delay
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[110] = (P_value);		
								setup_para.pon_delay=1;
							}
							else
							{
								valid_value = 3;
							}	
	*/						
				break;
				case 0xDE:   //reset_delay
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[111] = (P_value);		
								setup_para.reset_delay=1;
							}
							else
							{
								valid_value = 3;								
							}	
	*/						
				break;
				case 0xE0:  //reset control
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[112] = (P_value);		
								setup_para.reset_control=1;
							}
							else
							{
								valid_value = 3;								
							}
	*/						
				break;
				case 0xE2: //Anding
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[113] = (P_value);		
								setup_para.anding=1;
							}
							else
							{
								valid_value = 3;								
							}
	*/						
				break;
				case 0xE4:	//anding 1
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[114] = (P_value);		
								setup_para.anding1_para=1;
							}
							else
							{
								valid_value = 3;								
							}
	*/						
				break;
				case 0xE6:  //anding 2
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[115] = (P_value);		
								setup_para.anding2_para=1;
							}
							else
							{
								valid_value = 3;							
							}
	*/						
				break;
				case 0xE8:  //anding 2
							valid_value = 3;
	/*						
							if(P_value<=1)
							{
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[116] = (P_value);		
								setup_para.anding_relay=1;
							}
							else
							{
								valid_value = 3;								
							}
	*/						
				break;
				case 0xEA:							// STATUS
							valid_value = 1;	  		//valid_value = 1 -> valid data value	
				break;		
				
				case 0xEC:							// STATUS
							valid_value = 1;	  		//valid_value = 1 -> valid data value	
				break;
				
				case 0xEE:
					if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
					if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0	
					if(P_value >= 19850 && P_value < 19878)			// FOR RELAY TESTING	
					{		
						valid_value = 1;	  		//valid_value = 1 -> valid data value
						if ( P_value == 19851 )
						{
							buffer_4X[119] = 6;
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY1 = 1;
							RELAY2 = 1;
							RELAY3 = 1;
							RELAY4 = 1;
							RELAY5 = 1;
							RELAY6 = 1;
							RELAY7 = 1;
							RELAY8 = 1;
							RELAY9 = 1;
							RELAY10 = 1;
							RELAY11 = 1;
							RELAY12 = 1;
							ALARM_RELAY = 1;	
							for (Iterator_4X=0;Iterator_4X<12;Iterator_4X++)
							{
								buffer_4X[129+Iterator_4X] = 6;
							}
							buffer_4X[117] = 6;
						}
						else if ( P_value == 19850 )
						{
							buffer_4X[119] = 7;
							calibration_flag = 0;
							RELAY1 = 0;
							RELAY2 = 0;
							RELAY3 = 0;
							RELAY4 = 0;
							RELAY5 = 0;
							RELAY6 = 0;
							RELAY7 = 0;
							RELAY8 = 0;
							RELAY9 = 0;
							RELAY10 = 0;
							RELAY11 = 0;
							RELAY12 = 0;
							ALARM_RELAY = 0;							
							for (Iterator_4X=0;Iterator_4X<12;Iterator_4X++)
							{
								buffer_4X[129+Iterator_4X] = 7;
							}					
							buffer_4X[117] = 7;
						}						
						else if ( P_value == 19852 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY1 = 1;
							buffer_4X[129] = 6;
						}
						else if ( P_value == 19853 )
						{
//							calibration_flag = 0;
							RELAY1 = 0;
							buffer_4X[129] = 7;
						}
						else if ( P_value == 19854 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY2 = 1;
							buffer_4X[130] = 6;
						}
						else if ( P_value == 19855 )
						{
//							calibration_flag = 0;
							RELAY2 = 0;
							buffer_4X[130] = 7;
						}
						else if ( P_value == 19856 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY3 = 1;
							buffer_4X[131] = 6;
						}
						else if ( P_value == 19857 )
						{
//							calibration_flag = 0;
							RELAY3 = 0;
							buffer_4X[131] = 7;
						}
						else if ( P_value == 19858 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY4 = 1;
							buffer_4X[132] = 6;
						}
						else if ( P_value == 19859 )
						{
//							calibration_flag = 0;
							RELAY4 = 0;
							buffer_4X[132] = 7;
						}
						else if ( P_value == 19860 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY5 = 1;
							buffer_4X[133] = 6;
						}
						else if ( P_value == 19861 )
						{
//							calibration_flag = 0;
							RELAY5 = 0;
							buffer_4X[133] = 7;
						}
						else if ( P_value == 19862 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY6 = 1;
							buffer_4X[134] = 6;
						}
						else if ( P_value == 19863 )
						{
//							calibration_flag = 0;
							RELAY6 = 0;
							buffer_4X[134] = 7;
						}
						else if ( P_value == 19864 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY7 = 1;
							buffer_4X[135] = 6;
						}
						else if ( P_value == 19865 )
						{
//							calibration_flag = 0;
							RELAY7 = 0;
							buffer_4X[135] = 7;
						}
						else if ( P_value == 19866 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY8 = 1;
							buffer_4X[136] = 6;
						}
						else if ( P_value == 19867 )
						{
//							calibration_flag = 0;
							RELAY8 = 0;
							buffer_4X[136] = 7;
						}
						else if ( P_value == 19868 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;						
							RELAY9 = 1;
							buffer_4X[137] = 6;
						}
						else if ( P_value == 19869 )
						{
//							calibration_flag = 0;
							RELAY9 = 0;
							buffer_4X[137] = 7;
						}
						else if ( P_value == 19870 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY10 = 1;
							buffer_4X[138] = 6;
						}
						else if ( P_value == 19871 )
						{
//							calibration_flag = 0;
							RELAY10 = 0;
							buffer_4X[138] = 7;
						}
						else if ( P_value == 19872 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY11 = 1;
							buffer_4X[139] = 6;
						}
						else if ( P_value == 19873 )
						{
//							calibration_flag = 0;
							RELAY11 = 0;
							buffer_4X[139] = 7;
						}
						else if ( P_value == 19874 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							RELAY12 = 1;
							buffer_4X[140] = 6;
						}
						else if ( P_value == 19875 )
						{
//							calibration_flag = 0;
							RELAY12 = 0;
							buffer_4X[140] = 7;
						}
						else if ( P_value == 19876 )
						{
							calibration_flag = 1;
							eeprominit_flag = 0;
							ALARM_RELAY = 1;
							buffer_4X[117] = 6;
						}
						else if ( P_value == 19877 )
						{
//							calibration_flag = 0;
							ALARM_RELAY = 0;
							buffer_4X[117] = 7;
						}
					}
					else
					{
						valid_value = 3;							
					}	
				break;		
				
				case 0xF8:
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0									
						if(serial_no_unlock_flag == 0 && P_value == 1985) 
						{
							valid_value = 1;						
							serial_no_unlock_flag = 1;
						}
						else if(serial_no_unlock_flag == 1)
						{
							serial_no_unlock_flag = 0;
							if(P_value >= 1 && P_value <= 5 )
							{				
								valid_value = 1;	  		//valid_value = 1 -> valid data value
								buffer_4X[MAKE_CODE] = P_value;
								setup_para.pfc_make_code=1;
							}
							else
							{
								 valid_value = 3;
							}
						}
						else 
						{
							valid_value = 3;
						}
						break;
				break;
				
				case 0x11E:						// kw variation limit on modbus
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0					
						if ( P_value > 1 && P_value < 40 )
						{
							setup_para.kwvariation = 1;
							buffer_4X[KW_VARIATION_LIMIT] = P_value;
							valid_value = 1;	  		//valid_value = 1 -> valid data value	
						}
						else
						{
							valid_value = 3;							
						}	
				break;

				case 0x122:					// ct polarity detection on off
						valid_value = 3;							
/*						
						if ( P_value == 0 || P_value == 1 )
						{
							valid_value = 1;
							setup_para.ct_polarity = 1;
							buffer_4X[CT_POLARITY] = P_value;	// 143
						}
						else
						{
							valid_value = 3;							
						}						
*/						
				break;

				case 0x12E:					// view system faults on modbus
						if ((check_negative ( P_value )) == 1 )	 break; 	// 1 means -ve else 0
						if ((check_fractional ( P_value )) == 1 ) break; // 1 means fractional else 0				
						if ( P_value >= 0 && P_value < 12 )
						{
							valid_value = 1;
							buffer_4X[SYS_FAULT_LOG] = P_value;	// 143
						}
						else
						{
							valid_value = 3;							
						}
				break;
				
				default:
							valid_value = 3;
				break;
			}
		}
		if(valid_value == 1) 
		{
			//setupexit_flag = 1;
		}	
	}
	
	if(valid_value > 1)
	{
		Error_No = valid_value;
	 	send_exception();
	}
	else if (valid_value == 1)		// fill transmit buffer with response for device addr , address, no of registers
	{
	 	tx_cnt = 8;
	 	Tx_Response[2+tx_offset] = Rx_Query[2+rx_offset];	
	 	Tx_Response[3+tx_offset] = Rx_Query[3+rx_offset];
	 	Tx_Response[4+tx_offset] = Rx_Query[4+rx_offset];
	 	Tx_Response[5+tx_offset] = Rx_Query[5+rx_offset];
		
		if(Rx_Query[2+rx_offset]==0x02)						// check $$$$$ // SSK 23.11.16 0X22
		{
			write_user_assgn_eeprom();
			send_read4X();
		}
		else
		{
			if(((Rx_Query[2+rx_offset]==0x00) && (Rx_Query[3+rx_offset]==0x00)))
			{
				send_read4X();
			}
			else
			{
				send_read4X();
			}
		}
	} 	
}

void calibration_steps(void)
{
	if(P_value == 8453)
	{
		cal_flag.cal_in_process = 1;	//start cal
		cal_flag.cal_1stpt = 0;
		cal_flag.cal_2ndpt = 0;
		cal_flag.cal_3rdpt = 0;
		cal_flag.cal_4thpt = 0;
		cal_flag.cal_done  = 0;
	//	screen_no = 131;
	//	message_state = 1;				//to show message "cal"
		valid_value = 1;
	}
	if(P_value == 9999 && cal_flag.cal_in_process == 1)
	{
		eeprom_status.initialise_eeprom = 1;
//		init_cal_data();
		valid_value = 1;
	}
	if(P_value == 2141)					//1st Voltage cal point
	{
		cal_flag.cal_1stpt = 1;				// span 1 for gain switching
		cal_flag.cal_2ndpt = 0;
		cal_flag.cal_3rdpt = 0;
		cal_flag.cal_4thpt = 0;
		cal_flag.cal_in_process = 1;
		valid_value = 1;
	}
	if(P_value == 2142)					//2nd voltage cal point
	{
		cal_flag.cal_1stpt = 0;
		cal_flag.cal_2ndpt = 1;
		cal_flag.cal_3rdpt = 0;
		cal_flag.cal_4thpt = 0;
		valid_value = 1;
	//	screen_no = 131;
	//	message_state = 5;				//to show message "cal2"
	//	#if defined (RISH_RELAY_V)
	//		set_gain();
	//	#endif
	}
	if(P_value == 2143)					//1st current cal point
	{
		cal_flag.cal_1stpt = 0;
		cal_flag.cal_2ndpt = 0;
		cal_flag.cal_3rdpt = 1;
		cal_flag.cal_4thpt = 0;
		valid_value = 1;
	//	screen_no = 131;
	//	message_state = 6;				//to show message "cal"
	//	#if defined (RISH_RELAY_V)
	//		set_gain();
	//	#endif
	}
	if(P_value == 2144)					//2nd current cal point
	{
		cal_flag.cal_1stpt = 0;
		cal_flag.cal_2ndpt = 0;
		cal_flag.cal_3rdpt = 0;
		cal_flag.cal_4thpt = 1;
		valid_value = 1;
	//	screen_no = 131;
	//	message_state = 6;				//to show message "cal"
	//	#if defined (RISH_RELAY_V)
	//		set_gain();
	//	#endif
	}
	if(P_value == 2140)					//calibration fail
	{	
		cal_flag.cal_1stpt = 0;
		cal_flag.cal_2ndpt = 0;
		valid_value = 1; 
	//	screen_no = 131;
	//	message_state = 3;				//to show calibration "fail" message
	}

	if(P_value == 2137)					//offsets for voltage L-N
	{ 
		if(cal_flag.cal_1stpt == 1)
		{
			get_offset(&buffer_cal_offset[0],&buffer_cal_offset[1],&buffer_cal_offset[2]); 		// VLN 1st gain
		}
		else if(cal_flag.cal_2ndpt == 1)
		{
			get_offset(&buffer_cal_offset[3],&buffer_cal_offset[4],&buffer_cal_offset[5]);		// VLN 2nd gain
		}	
		else if(cal_flag.cal_3rdpt == 1)
		{
			get_offset(&buffer_cal_offset[6],&buffer_cal_offset[7],&buffer_cal_offset[8]); 		// In 1st gain
		}
		else if(cal_flag.cal_4thpt == 1)
		{
			get_offset(&buffer_cal_offset[9],&buffer_cal_offset[10],&buffer_cal_offset[11]); 	// In 2nd gain
		}
		valid_value = 1;
		cal_flag.cal_done = 1;
	}
	
/*	if(P_value == 2151)		//offsets for voltage L-L
	{
		else if(cal_flag.cal_1stpt == 1)
		{
			get_offset(&buffer_cal_offset[6],&buffer_cal_offset[7],&buffer_cal_offset[8]); 		// In 1st gain
		}
		else if(cal_flag.cal_2ndpt == 1)
		{
			get_offset(&buffer_cal_offset[9],&buffer_cal_offset[10],&buffer_cal_offset[11]); 	// In 2nd gain
		}
		valid_value = 1;
	}*/
}

void get_offset(float *cal_offset_1,float *cal_offset_2,float *cal_offset_3)
{	
	pntr_mod=(unsigned char *)cal_offset_1;
	load_pntr(11);
	
	pntr_mod=(unsigned char *)cal_offset_2;
	load_pntr(15);	

	pntr_mod=(unsigned char *)cal_offset_3;
	load_pntr(19);
}
void load_pntr(unsigned char pntr_add)
{
	*(pntr_mod+3) = Rx_Query[pntr_add+rx_offset];
	*(pntr_mod+2) = Rx_Query[pntr_add+1+rx_offset];
	*(pntr_mod+1) = Rx_Query[pntr_add+2+rx_offset];
	*pntr_mod     = Rx_Query[pntr_add+3+rx_offset];	
}

/*----------------------------------------------------PARAMETER-----------------------------------------------------*/
void Check_parameter(void)
{
	/****************************************************************************************************
	RX_query is having character data type. Buffer 4X has float data type. In this function character datatype is converterd into float.
	p_value contains data to be written
	store char to float here
	****************************************************************************************************/
	pntr_mod = (unsigned char*)(&P_value);
	
	if(Rx_Query[2+rx_offset]==0x00 && Rx_Query[3+rx_offset]==0x28)
	{
		if(swap_byte == 0)
		{				
			*(pntr_mod+3)= Rx_Query[7+rx_offset];
			*(pntr_mod+2)= Rx_Query[8+rx_offset];
			*(pntr_mod+1)= Rx_Query[9+rx_offset];
			*pntr_mod    = Rx_Query[10+rx_offset];			
		}
	  if(swap_byte == 1)
		{
			*(pntr_mod+3)= Rx_Query[9+rx_offset];
			*(pntr_mod+2)= Rx_Query[10+rx_offset];
			*(pntr_mod+1)= Rx_Query[7+rx_offset];
			*pntr_mod    = Rx_Query[8+rx_offset];			
			pntr_mod = (unsigned char*)(&P_value);			
			Rx_Query[7+rx_offset]=*(pntr_mod+3);
			Rx_Query[8+rx_offset]=*(pntr_mod+2);
			Rx_Query[9+rx_offset]=*(pntr_mod+1);
			Rx_Query[10+rx_offset]=*pntr_mod;
		}
	}
	else
	{	
		if(swap_byte == 0)
		{				
			*(pntr_mod+3)= Rx_Query[7+rx_offset];
			*(pntr_mod+2)= Rx_Query[8+rx_offset];
			*(pntr_mod+1)= Rx_Query[9+rx_offset];
			*pntr_mod    = Rx_Query[10+rx_offset];			
		}
		else if(swap_byte == 1)
		{
			*(pntr_mod+3)= Rx_Query[9+rx_offset];
			*(pntr_mod+2)= Rx_Query[10+rx_offset];
			*(pntr_mod+1)= Rx_Query[7+rx_offset];
			*pntr_mod    = Rx_Query[8+rx_offset];
			
			pntr_mod = (unsigned char*)(&P_value);
			
			Rx_Query[7+rx_offset]=*(pntr_mod+3);
			Rx_Query[8+rx_offset]=*(pntr_mod+2);
			Rx_Query[9+rx_offset]=*(pntr_mod+1);
			Rx_Query[10+rx_offset]=*pntr_mod;
		}
	}
}
/*--------------------------------TRANSMIT RESPONSE-----------------------------*/
void send_read11X(float data1_write_4x,float data2_write_4x )
{
	 unsigned char *ptr1, *ptr2;
	 unsigned char p;
	 tx_cnt = 17;
	 ptr1= (unsigned char *)&data1_write_4x;
	 ptr2= (unsigned char *)&data2_write_4x;
	 
	 Tx_Response[0+tx_offset] = Rx_Query[0+rx_offset];   // device address
	 Tx_Response[1+tx_offset] = 0X11;  	// function code
	 Tx_Response[2+tx_offset] = 0x0C;
	 Tx_Response[3+tx_offset] = 0XFF;
	 Tx_Response[4+tx_offset] = 0XFF;	 
	 if ( model_size == 96 )
	 {
		  Tx_Response[5+tx_offset] = 0X00;
		  Tx_Response[6+tx_offset] = 0X03;
	 }
	 else
	 {
		 Tx_Response[5+tx_offset] = 0X00;
		 Tx_Response[6+tx_offset] = 0X04;
	 }
	 Tx_Response[7+tx_offset]=*(ptr1+3);
	 Tx_Response[8+tx_offset]=*(ptr1+2);
	 Tx_Response[9+tx_offset]=*(ptr1+1);
	 Tx_Response[10+tx_offset]=*(ptr1);
	 Tx_Response[11+tx_offset]=*(ptr2+3);
	 Tx_Response[12+tx_offset]=*(ptr2+2);
	 Tx_Response[13+tx_offset]=*(ptr2+1);
	 Tx_Response[14+tx_offset]=*(ptr2);

	 crc = 0xFFFF;

	for(p=0; p <(tx_cnt-2);p++)
	{	
	    crc = crc ^ Tx_Response[p+tx_offset];
	    
		for(bit_cnt=0; bit_cnt < 8; bit_cnt++)
		{
			lsbcrc =(unsigned char)(crc & 0x0001);	
			crc = crc >> 1;
			if(lsbcrc)
		    	{
	 			crc = crc ^ POLYNOMIAL;	     
	 		}     
		}
	}
	c_Lbyte=(unsigned char)(crc & 0x00FF);	
	c_Hbyte=(unsigned char)((crc & 0xFF00)/256);
	      
	Tx_Response[15+tx_offset] = c_Lbyte;
	Tx_Response[16+tx_offset] = c_Hbyte;
	TRANSMIT_Response();
}

void TRANSMIT_Response(void)
{
	if(rx_offset ==0)
	{	
		chip_PODR =0;
		tx_intcnt = 0;
		// UART0_Start();   not required in code
		TxPtr = (char *)&Tx_Response[tx_intcnt+tx_offset];		
		transmit_data(TxPtr,tx_cnt);
	}
	if(rx_offset == 50)
	{	
		chip_PODR_usb = 0;
		tx_intcnt = 0;
		// UART0_Start();   not required in code
		TxPtr = (char *)&Tx_Response[tx_intcnt+tx_offset];		
		transmit_data(TxPtr,tx_cnt);
	}
}
/*--------------------------------TRANSMIT Disable-----------------------------*/
void tx_comp_disable_usb(void)
{
	if(usb_bit1.usb_tx_complete)
	{				
	    if(change_uart_setting_flag == 1) //baud rate for USB is fixed
		{
			Communication_setup();
			change_uart_setting_flag = 0;
		}   
		reset_usb(); //reset USB flags & init SCI		
	}
}	
void tx_comp_disable(void)
{	
	if(mod_bit1.tx_complete)
	{		
	    if(change_uart_setting_flag == 1)
		{
			Communication_setup();
			change_uart_setting_flag = 0;
		}
		reset_mod();  //reset modbus flags & init SCI		
	}
}
void write_user_assgn_eeprom(void)
{
	byte_cnt = Rx_Query[6]/2;
	
	for(Temp_i=0;Temp_i<byte_cnt;Temp_i++)
	{	
		pntr_mod=(unsigned char *)&user_map[Rx_Query[rx_offset+3]+Temp_i];
		*(pntr_mod+1) = Rx_Query[rx_offset+7 + (Temp_i*2)];
		*(pntr_mod) = Rx_Query[rx_offset + 8 + (Temp_i*2)];
	}	
	store_user_assign_mapp();
	// write all user assignable 4x reg. to EEPROM
}
void Communication_setup(void)
{	
	//modbus_setup = 16;
	switch (modbus_setup)
	{
		case 0:// 4800 No parity 1 stop bit
			BRR_setting=162;
			SMR_setting=0x00;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 448;
			LoadTimerForSecondDelay = 448;
		break;
		case 1: // 4800 No parity 2 stop bit
			BRR_setting=162;
			SMR_setting=0x08;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 448;
			LoadTimerForSecondDelay = 448;
		break;
		case 2: // 4800 even parity 1 stop bit
			BRR_setting=162;
			SMR_setting=0x20;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 448;
			LoadTimerForSecondDelay = 448;		
		break;
		case 3: // 4800 odd parity 1 stop bit
			BRR_setting=162;
			SMR_setting=0x30;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 448;
			LoadTimerForSecondDelay = 448;		
		break;			
		case 4:// 9600 No parity 1 stop bit
			BRR_setting=80;
			SMR_setting=0x00;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 224;
			LoadTimerForSecondDelay = 224;
		break;
			
		default:
		case 5:// 9600 No parity 2 stop bit
			BRR_setting=80;
			SMR_setting=0x08;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 224;
			LoadTimerForSecondDelay = 224;
		break;
		case 6:// 9600 even parity 1 stop bit
			BRR_setting=80;
			SMR_setting=0x20;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 224;
			LoadTimerForSecondDelay = 224;
		break;
		case 7:// 9600 odd parity 1 stop bit
			BRR_setting=80;
			SMR_setting=0x30;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 224;
			LoadTimerForSecondDelay = 224;
		break;		
		case 8:// 19200 No parity 1 stop bit
			BRR_setting=40;
			SMR_setting=0x00;
			SCMR_setting=0xF2;			
			LoadTimerForFirstDelay = 112;
			LoadTimerForSecondDelay = 112;
		break;
		case 9:// 19200 No parity 2 stop bit
			BRR_setting=40;
			SMR_setting=0x08;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 112;
			LoadTimerForSecondDelay = 112;
		break;
		case 10:// 19200 even parity 1 stop bit
			BRR_setting=40;
			SMR_setting=0x20;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 112;
			LoadTimerForSecondDelay = 112;
		break;
		case 11:// 19200 odd parity 1 stop bit
			BRR_setting=40;
			SMR_setting=0x30;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 112;
			LoadTimerForSecondDelay = 112;
		break;		
		case 12:// 38400 No parity 1 stop bit
			BRR_setting=19;
			SMR_setting=0x00;
			SCMR_setting=0xF2;			
			LoadTimerForFirstDelay = 56;
			LoadTimerForSecondDelay = 56;
		break;
		case 13:// 38400 No parity 2 stop bit
			BRR_setting=19;
			SMR_setting=0x08;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 56;
			LoadTimerForSecondDelay = 56;
		break;
		case 14:// 38400 even parity 1 stop bit
			BRR_setting=19;
			SMR_setting=0x20;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 56;
			LoadTimerForSecondDelay = 56;
		break;
		case 15:// 38400 odd parity 1 stop bit
			BRR_setting=19;
			SMR_setting=0x30;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 56;
			LoadTimerForSecondDelay = 56;
		break;	
		case 16://57600 No parity 1 stop bit
			BRR_setting=13;
			SMR_setting=0x00;
			SCMR_setting=0xF2;			
			LoadTimerForFirstDelay = 38;
			LoadTimerForSecondDelay = 38;
		break;
		case 17:// 57600 No parity 2 stop bit
			BRR_setting=13;
			SMR_setting=0x08;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 38;
			LoadTimerForSecondDelay = 38;
		break;
		case 18:// 57600 even parity 1 stop bit
			BRR_setting=13;
			SMR_setting=0x20;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 38;
			LoadTimerForSecondDelay = 38;
		break;
		case 19:// 57600 odd parity 1 stop bit
			BRR_setting=13;
			SMR_setting=0x30;
			SCMR_setting=0xF2;
			LoadTimerForFirstDelay = 38;
			LoadTimerForSecondDelay = 38;
		break;
	}
}

void timer_reload_ISR_usb(void)
{
	MTU.TSTR.BIT.CST2 = 0; //stop timer 
	if(mod_bit3.usb_1timeout == 1)		// 1.5CH elaped now check 3.5CH time does elaped?
	{
		mod_bit3.usb_2timein = 1; 		// 3.5CH does not elaped
		mod_bit3.usb_1timeout = 0;		// Make 1.5CH timeout not elaped
		start_timer_usb(152);                  //random count loaded  150
		//start_timer(LoadTimerForSecondDelay);
	}
	else
	{  
		mod_bit3.usb_2timeout = 1;		//3.5CH elaped send communiccation timeout reached
		// stop modbus
	}	   	
}	

void timer_reload_ISR(void)
{	
	MTU.TSTR.BIT.CST1 = 0; //stop timer 
	if(mod_bit3.Modbus_1timeout == 1)		// 1.5CH elaped now check 3.5CH time does elaped?
	{
		mod_bit3.Modbus_2timein = 1; 		// 3.5CH does not elaped
		mod_bit3.Modbus_1timeout = 0;		// Make 1.5CH timeout not elaped
		start_timer(LoadTimerForSecondDelay);		
	}
	else
	{  
		mod_bit3.Modbus_2timeout = 1;		//3.5CH elaped send communiccation timeout reached
//		LED2 = 1;
		// stop modbus
	}  	
}

void serial_port_ISR_usb(void)
{	
	Rx_Query[rx_cnt_usb+50] = rx_data_usb;  
	start_timer_usb(150); //Init_timer -> 1.5CH timer initialization
	if(mod_bit3.usb_2timein == 1)				//1.5CH ime elaped but next query received
	{
		mod_bit3.usb_2timein = 0; 
		mod_bit3.usb_2timeout = 0; 
		rx_cnt_usb=0;  	
	}
	rx_cnt_usb++;
	if(rx_cnt_usb>49)
	{
		rx_cnt_usb=0;
	}	
	mod_bit3.usb_1timeout = 1;  				
}

void serial_port_ISR(void)
{	
	Rx_Query[rx_cnt_modbus] = rx_data;			
	start_timer(LoadTimerForFirstDelay);	        
   	if(mod_bit3.Modbus_2timein == 1)		//1.5CH ime elaped but next query received
  	{
   		mod_bit3.Modbus_2timein = 0; 
   		mod_bit3.Modbus_2timeout = 0; 
		rx_cnt_modbus=0;  	
  	}
	rx_cnt_modbus++;
	
  	if(rx_cnt_modbus>49)
  	{
  		rx_cnt_modbus=0;
	}
 	mod_bit3.Modbus_1timeout = 1;  				
}

void Excep_MTU1_TGIA1(void)
{
	timer_reload_ISR();	
}

void Excep_MTU2_TGIA2(void)
{
	timer_reload_ISR_usb();
}

void timer_init(void)
{		
	SYSTEM.PRCR.WORD = 0xA502;//write enable
	SYSTEM.MSTPCRA.BIT.MSTPA9 = 0;//stop timer module
	SYSTEM.PRCR.WORD = 0xA500;//write disable
	
	MTU.TSTR.BIT.CST1 = 0;// stop timer	
	
	MTU.TRWER.BIT.RWE=01;//Read/write access to the registers is enabled	
	MTU.TSYR.BIT.SYNC1=0;
	MTU1.TCNT = 0;
	MTU1.TGRA = 0;   
	MTU1.TGRB = 0; 
	MTU1.TCR.BYTE = 0x26;  //frequency division by 256,Rising Edge,Counter Clear source=> TGRA compare match
	MTU1.TMDR.BYTE = 0;  //normal mode	
	MTU1.TIOR.BYTE=0x03;	//Initial output is low.	//Toggle output at compare match.
	ICU.IPR[121].BIT.IPR = 12;// mod_timer interrupt priority
	ICU.IPR[122].BIT.IPR = 12;// mod_timer interrupt priority
	ICU.IPR[123].BIT.IPR = 3;// mod_timer overflow interrupt priority
}

void timer_init_usb(void)
{
	SYSTEM.PRCR.WORD = 0xA502;//write enable
	SYSTEM.MSTPCRA.BIT.MSTPA9 = 0;//stop timer module
	SYSTEM.PRCR.WORD = 0xA500;//write disable	
	MTU.TSTR.BIT.CST2 = 0;// stop timer 2		
	MTU.TRWER.BIT.RWE=01;//Read/write access to the registers is enabled	
	MTU.TSYR.BIT.SYNC2=0;  //MTU2.TCNT operates independently	
	MTU2.TCNT = 0;
	MTU2.TGRA = 0;   
	MTU2.TGRB = 0; 
	MTU2.TCR.BYTE = 0x23;  //frequency division by 64 ,Rising Edge,Counter Clear source=> TGRA compare match
	MTU2.TMDR.BYTE = 0;  //normal mode
	MTU2.TIOR.BYTE=0x03;	//Initial output is low. //Toggle output at compare match.
	ICU.IPR[125].BIT.IPR = 7;// usb_timer interrupt priority
	ICU.IPR[126].BIT.IPR = 7;// usb_timer interrupt priority
	ICU.IPR[127].BIT.IPR = 2;// usb_timer overflow interrupt priority
}

void start_timer_usb(int timer_count_usb)
{
	MTU.TSTR.BIT.CST2 = 0;// stop timer
	MTU2.TCNT = 0x0000;  // TC_AM
   	MTU2.TGRA = timer_count_usb; //value adjusted according to baud rate
	MTU2.TIER.BIT.TGIEA=01;//Interrupt requests enabled
	ICU.IER[0x0F].BIT.IEN5 = 1;
	MTU2.TSR.BIT.TCFD=01;//TCNT counts up	
	MTU.TSTR.BIT.CST2 = 1; //start timer
}

void start_timer(int timer_count)
{
	MTU.TSTR.BIT.CST1 = 0;// stop timer
	MTU1.TCNT = 0x0000; // TC_AM
  	MTU1.TGRA = timer_count; //value adjusted according to baud rate
	MTU1.TIER.BIT.TGIEA=01;//Interrupt requests enabled
	ICU.IER[0x0F].BIT.IEN1 = 1;
	MTU1.TSR.BIT.TCFD=01;//TCNT counts up	
	MTU.TSTR.BIT.CST1 = 1; //start timer
}

void boot_load(void)	//PN 06/11
{
	if(mod_bit3.switch_to_bootloader == 1)
	{
		mod_bit3.switch_to_bootloader = 0;		
		//about 70msec delay added for meter to give response to last write query
		//required for slower baud rates
		delay_ms(70);		
		SYSTEM.PRCR.WORD = 0xA502;      
		SYSTEM.SWRR = 0xA501;                // Software Reset
		SYSTEM.PRCR.WORD = 0xA500;
	}
}