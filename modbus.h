#include "CG_userdefine.h"
#include "stdbool.h"

const unsigned char addr_code[41]={ 0x00,0x02,0x04,0x06,0x08,0x0A,0x0C,0x0E,0x10,0x12,0x14,0x16,0x18,0x1A,0x1C,0x1E,
						  	 0x20,0x22,0x24,0x26,0x28,0x2A,0x2C,0x2E,0x30,0x32,0x34,0x36,0x38,0x3A,0x3C,0x3E,
	     				   			0x40,0x42,0x44,0x46,0x48,0x4A,0x4C,0x4E,0x50};
 
const unsigned char no_of_reg_code[41]={ 0x00,0x02,0x04,0x06,0x08,0x0a,0x0c,0x0e,0x10,0x12,0x14,0x16,0x18,0x1a,0x1c,
	                            0x1e,0x20,0x22,0x24,0x26,0x28,0x2a,0x2c,0x2e,0x30,0x32,0x34,0x36,0x38,0x3a,
	                            0x3c,0x3e,0x40,0x42,0x44,0x46,0x48,0x4a,0x4c,0x4e,0x50};

// extern variables

extern float volt_span_offset[12]; 		// 48
extern float curr_span_offset[24];		// 96
extern float curr_span_offset_5A[6];		// 24
extern float err_angle[9];				// 36
extern float betacal[9];					// 36
extern float Again[9];					// 36
extern int rtc_data[7];
extern float maximum_switching;
extern bool calibration_flag;
extern bool sysvoltage_flag;
extern bool syscurrent_flag;
extern bool eeprominit_flag;
extern bool ok_flag;
extern unsigned char rtc_detect_flag,modbus_card_detect;
extern float buffer_cal_offset[30];		// buffer to store calibration offset
extern float freq; 
extern float default_init;
extern char screen_no;
extern bool Pwd_access;
extern bool Pwd_access_adv;
extern unsigned char bankaction_parameter_changed_flag;
extern float buffer_setpoints[120];
extern float step_size_actual,total_bank_addition,larget_bank_value;
extern float 	model_size;
extern unsigned char start_test_run_led;

extern struct
{
	unsigned update_demand_time:1;
	unsigned energy_factor_change:1;
	unsigned enop_changed_flag:1;
	unsigned change_CT_PT:1;
	unsigned change_energy_digit_count:1;
	unsigned b5:1;
	unsigned b6:1;
	unsigned b7:1;
}update_4_X;

extern struct
{
	unsigned set_1:1;
	unsigned set_2:1;
	unsigned set_3:1;
	unsigned set_4:1;
	unsigned set_5:1;
	unsigned set_6:1;
	unsigned set_7:1;
	unsigned set_8:1;
	unsigned GROUP:1;
	unsigned GROUP0:1;
	unsigned GROUPC:1;
	unsigned GROUP1:1;
	unsigned GROUP2:1;
	unsigned GROUP3:1;	
	unsigned GROUP4:1;
	unsigned GROUP5:1;
}update_eeprom;

extern struct 
{
	unsigned reset_master:1;
	unsigned reset_energy_user:1;
	unsigned reset_demand_user:1;
	unsigned reset_minimum_user:1;
	unsigned reset_maximum_user:1;
	unsigned reset_hours_user:1;
	unsigned reset_interruption_user:1;
	unsigned reset_capacitor_switching_user:1;
	
}reset_parameters_user_1;

extern struct
{
	unsigned data_corrupt_flag:1;
	unsigned corrupt_data_rewrite_flag:1;	
  	unsigned initialise_eeprom:1;
  	unsigned b3:1;
  	unsigned b4:1;
  	unsigned b5:1;
  	unsigned b6:1;
  	unsigned b7:1;  	
}eeprom_status;

// extern function

#ifdef EEPROM_upto16K
	extern unsigned char *setup_ptr;
	extern void EEPROM_write(unsigned char page_adr,unsigned char byte_adr,unsigned char *data_ptr,unsigned char wrt_len,unsigned char backup_page_adr,unsigned char backup_byte_adr,unsigned char crc_page_adr,unsigned char crc_byte_adr,unsigned char *crc_start_adr,unsigned char crc_len,unsigned char backup_crc_page_adr,unsigned char backup_crc_byte_adr);
	extern int EEPROM_read(unsigned char page_adr,unsigned char byte_adr,unsigned char *data_ptr,unsigned char read_len,unsigned char backup_page_adr,unsigned char backup_byte_adr,unsigned char crc_page_adr,unsigned char crc_byte_adr,unsigned char *crc_start_adr,unsigned char crc_len,unsigned char backup_crc_page_adr,unsigned char backup_crc_byte_adr);
#endif


#ifdef EEPROM_above32K
	extern unsigned char *setup_ptr;
	extern void EEPROM_write(unsigned int byte_adr,unsigned char *data_ptr,unsigned char wrt_len,unsigned int backup_byte_adr,unsigned int crc_byte_adr,unsigned char *crc_start_adr,unsigned char crc_len,unsigned int backup_crc_byte_adr);
	extern int EEPROM_read(unsigned int byte_adr,unsigned char *data_ptr,unsigned char read_len,unsigned int backup_byte_adr,unsigned int crc_byte_adr,unsigned char *crc_start_adr,unsigned char crc_len,unsigned int backup_crc_byte_adr);
#endif

extern void dac_load_output(unsigned int dac_cnt);
extern unsigned int calc_dac_out(float, float, float, float, float, float, float);
extern void init_eeprom_default(void);
extern void init_cal_data(void);
extern void store_user_assign_mapp(void);	//PN 22/11

// local variables

unsigned char i_mod;
unsigned char fault_number_modbus;
unsigned char fault_para_modbus;
float upper_limit_mod;
float lower_limit_mod;
unsigned int remainder_p;
float temp_mod;
unsigned char relay_testing;
bool change_uart_setting_flag;
bool swap_flag;
unsigned char serial_no_unlock_flag;
bool rs_485_setup_change_flag;
char BRR_setting=13,SMR_setting=00,SCMR_setting=0xF2;
unsigned char rx_offset, tx_offset;
char *TxPtr;
unsigned char DEVICE_ADDR = 1;   //addition
unsigned char swap_byte;    
unsigned char valid_val1;
unsigned char Rx_Query[100];
unsigned char rx_cnt;
unsigned char rx_cnt_modbus;
unsigned char rx_cnt_usb;
unsigned char tx_cnt;
unsigned char byte_cnt;
unsigned char Tx_Response[220];
unsigned char c_Hbyte;
unsigned char c_Lbyte;
unsigned char Error_No;
unsigned char valid_value;
unsigned char *pntr_mod;
unsigned char loop_cnt;
unsigned char bit_cnt;
unsigned char lsbcrc;
unsigned char tx_intcnt;
unsigned char bank_delay_chng_flag;
unsigned char rx_data;
unsigned char rx_data_usb;  
unsigned char modbus_setup;
unsigned char baud_rate;
unsigned char Temp_i;
unsigned char temp_4x;
unsigned int crc;
unsigned int POLYNOMIAL;
unsigned short user_map[20];
unsigned int  LoadTimerForFirstDelay=447;
unsigned int  LoadTimerForSecondDelay=1118;
unsigned int master_pwd;
unsigned int master_pwd_adv;
float P_value;
float buffer_4X[200];
float buffer_3X[500];
unsigned long buffer_3XA_long[50];
struct 
{
 	unsigned tx_complete:1;	
  	unsigned Func04_flag:1;
  	unsigned Func03_flag:1;
  	unsigned Func16_flag:1;
  	unsigned addrerror_flag:1;
  	unsigned no_of_pts_err_flag:1;
  	unsigned Invalid_Data_flag:1;
  	unsigned Fun_code_err_flag:1;
	unsigned rx_err_flag:1;
  	//unsigned slave_busy:1;  	
	//unsigned slave_fail:1;	
}mod_bit1;

struct 
{ 	
	unsigned usb_tx_complete:1;
  	unsigned usb_Func04_flag:1;
  	unsigned usb_Func03_flag:1;
  	unsigned usb_Func16_flag:1;
  	unsigned usb_addrerror_flag:1;
  	unsigned usb_no_of_pts_err_flag:1;
  	unsigned usb_Invalid_Data_flag:1;
  	unsigned usb_Fun_code_err_flag:1;
	unsigned usb_rx_err_flag:1;
  	//unsigned usb_slave_busy:1;  	
	//unsigned usb_slave_fail:1;	
}usb_bit1;

struct 
{
 	unsigned Modbus_1timeout:1;
  	unsigned Modbus_2timein:1;
  	unsigned Modbus_2timeout:1;
  	unsigned usb_1timeout:1;
  	unsigned usb_2timein:1;
  	unsigned usb_2timeout:1;
	unsigned boot_access:1; // initially at main	//PN 06/11
	unsigned switch_to_bootloader:1; // initially at main
}mod_bit3;
	
struct 
{
	unsigned cal_done:1;
  	unsigned cal_in_process:1;
  	unsigned cal_1stpt:1;
  	unsigned cal_2ndpt:1;
  	unsigned cal_3rdpt:1;
  	unsigned cal_4thpt:1;
  	unsigned cal_status:1;
  	unsigned b7:1;
	
}cal_flag;

//modbus flags
//all flags are arranged and named according to buffer 4X
struct
{
	unsigned demand_integration_time:1;
	unsigned energy_display_on_modbus:1;
	unsigned syst_nom_volt:1;
	unsigned syst_nom_current:1;
	unsigned syst_type:1;
	unsigned rtc_format:1;
	unsigned rtc_day:1;	
	unsigned rs485_code:1;
	unsigned node_address:1;	
	unsigned rtc_minute:1;
	unsigned rtc_date:1;
	unsigned rtc_hour:1;
	unsigned rtc_month:1;
	unsigned rtc_year:1;	
	unsigned pt_primary:1;
	unsigned ct_primary:1;
	unsigned syst_power:1;
	unsigned enrgy_digit_reset_cnt:1;
	unsigned reg_order:1;
	unsigned ct_secondary:1;
	unsigned pt_secondary:1;
	//for relay setup
	//for relay setup
	unsigned relay1_trip_buzz:1;
	unsigned relay2_trip_buzz:1;
	unsigned relay1_trip_ener:1;
	unsigned relay2_trip_ener:1;	
	unsigned passwrd:1;
	unsigned phasei:1;
	unsigned phasev:1;
	unsigned autoscroll:1;
	unsigned noise_cutoff:1;
	unsigned enrgy_updation_rate:1;
	unsigned factory_reset:1;
	unsigned backlite:1;
	unsigned impulse_modbus:1;
	unsigned va_calculation_method:1;
	unsigned impulse_rate:1;
	unsigned max_switch_pwr:1;
	unsigned avg_time:1;
	unsigned serial_number:1;
	unsigned model_number:1;
	unsigned version_number:1;
	unsigned userscreen:1;
	unsigned userscreen1:1;
	unsigned userscreen2:1;
	unsigned userscreen3:1;
	unsigned userscreen4:1;
	unsigned userscreen5:1;
	unsigned userscreen6:1;
	unsigned userscreen7:1;
	unsigned userscreen8:1;
	unsigned userscreen9:1;	
	unsigned userscreen10:1;	
	unsigned switchin_time:1;
	unsigned switchoff_time:1;
	unsigned discharge_time:1;
	unsigned controlling_mode:1;
	unsigned target_pf_modbus:1;
	unsigned end_stop_modbus:1;
	unsigned step_kvar:1;
	unsigned threshold:1;
	unsigned control_series_modbus:1;
	unsigned bank_1_kvar:1;
	unsigned bank_2_kvar:1;
	unsigned bank_3_kvar:1;
	unsigned bank_4_kvar:1;
	unsigned bank_5_kvar:1;
	unsigned bank_6_kvar:1;
	unsigned bank_7_kvar:1;
	unsigned bank_8_kvar:1;
	unsigned bank_9_kvar:1;
	unsigned bank_10_kvar:1;
	unsigned bank_11_kvar:1;
	unsigned bank_12_kvar:1;
	unsigned manual_mode_modbus:1;
	unsigned bank_1_status:1;		//auto/fixed/faulty
	unsigned bank_2_status:1;	
	unsigned bank_3_status:1;	
	unsigned bank_4_status:1;	
	unsigned bank_5_status:1;	
	unsigned bank_6_status:1;	
	unsigned bank_7_status:1;	
	unsigned bank_8_status:1;	
	unsigned bank_9_status:1;	
	unsigned bank_10_status:1;	
	unsigned bank_11_status:1;	
	unsigned bank_12_status:1;	
	unsigned ctest:1;
	unsigned autoinit_enable:1;
	unsigned cfault:1;
	unsigned switch_op_warning:1;
	unsigned testcap_count:1;
	unsigned ctpolarity:1;
	unsigned contrast:1;
	unsigned automask:1;
	unsigned kwvariation:1;	
	unsigned buffer_setpnt_update:1;
	unsigned bat_low:1;
	unsigned bank_delay_ms:1;
	unsigned disp_bank_val:1;
	unsigned bank_switch_addrs:1;
	unsigned kw_variation_addrs:1;
	unsigned pon_delay:1;
	unsigned reset_delay:1;
	unsigned reset_control:1;
	unsigned anding:1;
	unsigned anding1_para:1;
	unsigned anding2_para:1;
	unsigned anding_relay:1;
	unsigned passwrd1:1;
	unsigned syst_nom_freq:1;
	unsigned ct_polarity:1;
	unsigned bankvalue_mode:1;
	unsigned autosysangle:1;
	unsigned autosystype:1;	
	unsigned systypemode:1;
	unsigned pfc_make_code:1;
	unsigned automodel:1;	
}setup_para;

// local function declaration

void boot_load(void);
void ModbusInit(void);
void ModbusProcess(void);
void RESET_Modbus(void);
void check_start_address(void);
void check_no_of_pts(void);
void Valid_data(void);
void decide_response(void);
void send_read4X(void);
void send_write4X(void);
void send_exception(void);
void Check_parameter(void);
void TRANSMIT_Response(void);
void tx_comp_disable(void);
void tx_comp_disable_usb(void);
void reset_par(void);
void Mod_Analog_out_val(void);
void ModBus_ChkPwd(void);
void write_user_assgn_eeprom(void);
void timer_reload_ISR(void);
void timer_reload_ISR_usb(void);
void serial_port_ISR(void);
void serial_port_ISR_usb(void);
unsigned char validate_month ( float );
unsigned char validate_date ( float );
unsigned char validate_year ( float );
void ModBus_ChkPwd_adv ( void );
void Communication_setup(void);
void check_start_address_usb(void);
void read_data_for_transmit(void);
void reset_mod(void);
void reset_usb(void);
void user_screens_modbus(void);
void calibration_steps(void);
void calibrationVAF(void);
void get_offset(float *cal_offset_1,float *cal_offset_2,float *cal_offset_3);
void load_pntr(unsigned char pntr_add);
unsigned char check_fractional (float);		
unsigned char  check_negative (float);
void send_read11X(float data1_write_4x,float data2_write_4x );

#pragma interrupt (Excep_MTU1_TGIA1(vect=121))

void Excep_MTU1_TGIA1(void);
void timer_init(void);
void start_timer(int timer_count);

#pragma interrupt (Excep_MTU2_TGIA2(vect=125))

void Excep_MTU2_TGIA2(void);
void timer_init_usb(void);
void start_timer_usb(int timer_count_usb);
