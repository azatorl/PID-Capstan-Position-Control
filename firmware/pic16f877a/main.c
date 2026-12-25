#include <16F877A.h>
#device ADC=10

#fuses HS, NOWDT, NOPROTECT, NOLVP, PUT
#use delay(clock=20000000)

#use rs232(baud=9600, parity=N, xmit=PIN_C6, rcv=PIN_C7, bits=8, errors)

#bit RCSTA_FERR = 0x18.2

// --- CALIBRATION AND SAFETY CONSTANTS ---
#define ADC_MIN_CAL   557
#define ADC_MAX_CAL   682
#define ANGLE_SPAN    36.6

#define PWM_MAX       450
#define DEADBAND_DEG  0.5
#define TS_MS         50
#define TS_SEC        0.05
#define T1_PRELOAD    34286   // 20 MHz, 1:8 prescaler -> exactly 50 ms

#define CMD_BUF_SIZE  24

// --- UART COMMAND BUFFER ---
char cmd_buf[CMD_BUF_SIZE];
char cmd_work[CMD_BUF_SIZE];
volatile unsigned int8  cmd_idx = 0;
volatile int1           cmd_ready = 0;
volatile unsigned int16 ferr_count = 0;

volatile int1 tick_50ms = 0;

// --- CONTROL VARIABLES ---
int1           ctrl_active = 0;
unsigned int8  ctrl_mode   = 0;    // 0: P, 1: PI, 2: PID
float          ref_angle   = 18.0;
float          kp_gain     = 10.0;
float          ki_gain     = 2.0;
float          kd_gain     = 0.5;
float          i_term      = 0.0;
float          d_filt      = 0.0;
float          prev_angle  = 0.0;

unsigned int16 jog_pwm     = 200;
unsigned int32 time_ms     = 0;
int8           last_dir    = 2;

#INT_RDA
void uart_rx_isr(void)
{
   int1 ferr = RCSTA_FERR;
   char c = getc();

   if(ferr)
   {
      ferr_count++;
      return;
   }
   if(cmd_ready) return;

   if(c == '\r' || c == '\n')
   {
      if(cmd_idx > 0)
      {
         cmd_buf[cmd_idx] = '\0';
         cmd_ready = 1;
         cmd_idx = 0;
      }
   }
   else if(c >= 32 && c <= 126)
   {
      if(c >= 'a' && c <= 'z') c -= 32;
      if(cmd_idx < (CMD_BUF_SIZE - 1))
      {
         cmd_buf[cmd_idx++] = c;
      }
   }
}

#INT_TIMER1
void timer1_isr(void)
{
   set_timer1(T1_PRELOAD);
   tick_50ms = 1;
}

float parse_float_from(unsigned int8 idx)
{
   float result = 0.0;
   float frac_div = 10.0;

   while(idx < CMD_BUF_SIZE && cmd_work[idx] >= '0' && cmd_work[idx] <= '9')
   {
      result = (result * 10.0) + (float)(cmd_work[idx] - '0');
      idx++;
   }
   if(idx < CMD_BUF_SIZE && cmd_work[idx] == '.')
   {
      idx++;
      while(idx < CMD_BUF_SIZE && cmd_work[idx] >= '0' && cmd_work[idx] <= '9')
      {
         result += (float)(cmd_work[idx] - '0') / frac_div;
         frac_div *= 10.0;
         idx++;
      }
   }
   return result;
}

unsigned int16 read_adc_avg(void)
{
   unsigned int16 sum = 0;
   unsigned int8 i;

   set_adc_channel(0);
   delay_us(20);
   for(i = 0; i < 8; i++)
   {
      sum += read_adc();
      delay_us(20);
   }
   return (sum >> 3);
}

float adc_to_angle(unsigned int16 adc)
{
   return ((float)((signed int16)adc - (signed int16)ADC_MIN_CAL) * ANGLE_SPAN)
          / (float)(ADC_MAX_CAL - ADC_MIN_CAL);
}

void motor_stop(void)
{
   unsigned int16 zero_duty = 0;
   set_pwm1_duty(zero_duty);
}

void reset_controller_states(void)
{
   i_term = 0.0;
   d_filt = 0.0;
   prev_angle = adc_to_angle(read_adc_avg());
}

// Motor drive with direction-dependent mechanical limit protection
// signed_pwm > 0 : ADC increases (RD0=LOW)
// signed_pwm < 0 : ADC decreases (RD0=HIGH)
signed int16 motor_drive_safe(signed int16 signed_pwm, unsigned int16 adc_now)
{
   unsigned int16 pwm_mag;
   int8 req_dir;

   if(signed_pwm > 0 && adc_now >= ADC_MAX_CAL)
   {
      motor_stop();
      return 0;
   }
   if(signed_pwm < 0 && adc_now <= ADC_MIN_CAL)
   {
      motor_stop();
      return 0;
   }
   if(signed_pwm == 0)
   {
      motor_stop();
      return 0;
   }

   if(signed_pwm > 0)
   {
      req_dir = 0;
      pwm_mag = (unsigned int16)signed_pwm;
   }
   else
   {
      req_dir = 1;
      pwm_mag = (unsigned int16)(-signed_pwm);
   }

   if(pwm_mag > PWM_MAX)
   {
      pwm_mag = PWM_MAX;
      signed_pwm = (req_dir == 0) ? (signed int16)PWM_MAX : -(signed int16)PWM_MAX;
   }

   if(req_dir != last_dir)
   {
      motor_stop();
      delay_us(500);
      if(req_dir == 0) output_low(PIN_D0);
      else             output_high(PIN_D0);
      delay_us(200);
      last_dir = req_dir;
   }

   set_pwm1_duty(pwm_mag);
   return signed_pwm;
}

// Short manual jog (only works while the controller is stopped)
// dir=1 (F): RD0=HIGH -> ADC/angle decreases
// dir=0 (B): RD0=LOW  -> ADC/angle increases
void manual_jog(int1 dir)
{
   unsigned int16 adc_now;
   float ang_now;

   motor_stop();
   delay_ms(5);

   if(dir) output_high(PIN_D0);
   else    output_low(PIN_D0);
   delay_ms(2);

   set_pwm1_duty(jog_pwm);
   delay_ms(150);
   motor_stop();
   delay_ms(60);

   last_dir = 2; // Force a direction pin refresh in the next closed-loop cycle
   adc_now = read_adc_avg();
   ang_now = adc_to_angle(adc_now);
   printf("JOG %c | ADC=%lu | ANG=%.1f\r\n", dir ? 'F' : 'B', adc_now, ang_now);
}

void print_status(void)
{
   unsigned int16 adc_now = read_adc_avg();
   float ang_now = adc_to_angle(adc_now);

   printf("ST|RUN=%u|M=%u|REF=%.1f|ANG=%.1f", ctrl_active, ctrl_mode, ref_angle, ang_now);
   printf("|ADC=%lu|KP=%.2f|KI=%.2f|KD=%.2f\r\n", adc_now, kp_gain, ki_gain, kd_gain);
}

void main(void)
{
   unsigned int8  i;
   unsigned int16 adc_val;
   float          angle_val, error_val;
   float          p_term, d_raw, d_term, u_ctrl;
   signed int16   pwm_cmd, pwm_applied;
   float          val_f;

   set_tris_a(0b00000001);
   set_tris_c(0b11000000);
   set_tris_d(0b00000000);

   output_low(PIN_C2);
   output_low(PIN_D0);

   setup_adc_ports(AN0);
   setup_adc(ADC_CLOCK_DIV_32);
   set_adc_channel(0);
   delay_ms(50);
   read_adc_avg(); // Dummy read after power-up

   setup_ccp1(CCP_PWM);
   setup_timer_2(T2_DIV_BY_16, 255, 1);
   motor_stop();

   setup_timer_1(T1_INTERNAL | T1_DIV_BY_8);
   set_timer1(T1_PRELOAD);

   while(kbhit()) getc();

   clear_interrupt(INT_RDA);
   clear_interrupt(INT_TIMER1);
   enable_interrupts(INT_RDA);
   enable_interrupts(INT_TIMER1);
   enable_interrupts(GLOBAL);

   delay_ms(200);
   printf("\r\n=== ASAMA 5-6: P / PI / PID + JOG ===\r\n");
   printf("MODE=P|PI|PID, REF, KP, KI, KD\r\n");
   printf("START, STOP, STATUS, F, B, JOG=200\r\n");
   print_status();

   while(TRUE)
   {
      // 1) COMMAND HANDLING
      if(cmd_ready)
      {
         for(i = 0; i < CMD_BUF_SIZE; i++)
         {
            cmd_work[i] = cmd_buf[i];
            if(cmd_buf[i] == '\0') break;
         }
         cmd_ready = 0;

         if((cmd_work[0] == 'S' && cmd_work[1] == '\0') ||
            (cmd_work[0] == 'S' && cmd_work[1] == 'T' && cmd_work[2] == 'O' && cmd_work[3] == 'P'))
         {
            ctrl_active = 0;
            motor_stop();
            reset_controller_states();
            printf("STOP -> Durduruldu.\r\n");
         }
         else if(cmd_work[0] == 'S' && cmd_work[1] == 'T' && cmd_work[2] == 'A' && cmd_work[3] == 'R')
         {
            time_ms = 0;
            reset_controller_states();
            ctrl_active = 1;
            printf("time_ms,reference,adc,angle,error,pwm,mode\r\n");
         }
         else if(cmd_work[0] == 'S' && cmd_work[1] == 'T' && cmd_work[2] == 'A' && cmd_work[3] == 'T')
         {
            print_status();
         }
         else if(cmd_work[0] == 'F' && cmd_work[1] == '\0')
         {
            if(ctrl_active) printf("ONCE STOP GONDERIN\r\n");
            else manual_jog(1);
         }
         else if(cmd_work[0] == 'B' && cmd_work[1] == '\0')
         {
            if(ctrl_active) printf("ONCE STOP GONDERIN\r\n");
            else manual_jog(0);
         }
         else if(cmd_work[0] == 'J' && cmd_work[1] == 'O' && cmd_work[2] == 'G' && cmd_work[3] == '=')
         {
            val_f = parse_float_from(4);
            if(val_f > (float)PWM_MAX) val_f = (float)PWM_MAX;
            jog_pwm = (unsigned int16)val_f;
            printf("OK -> JOG PWM=%lu\r\n", jog_pwm);
         }
         else if(cmd_work[0] == 'M' && cmd_work[1] == 'O' && cmd_work[2] == 'D' && cmd_work[3] == 'E' && cmd_work[4] == '=')
         {
            if(cmd_work[5] == 'P' && cmd_work[6] == '\0')
            {
               ctrl_mode = 0;
               reset_controller_states();
               printf("OK -> MODE=P\r\n");
            }
            else if(cmd_work[5] == 'P' && cmd_work[6] == 'I' && cmd_work[7] == '\0')
            {
               ctrl_mode = 1;
               reset_controller_states();
               printf("OK -> MODE=PI\r\n");
            }
            else if(cmd_work[5] == 'P' && cmd_work[6] == 'I' && cmd_work[7] == 'D')
            {
               ctrl_mode = 2;
               reset_controller_states();
               printf("OK -> MODE=PID\r\n");
            }
            else
            {
               printf("HATALI MODE (P/PI/PID)\r\n");
            }
         }
         else if(cmd_work[0] == 'R' && cmd_work[1] == 'E' && cmd_work[2] == 'F' && cmd_work[3] == '=')
         {
            val_f = parse_float_from(4);
            if(val_f < 0.0) val_f = 0.0;
            if(val_f > ANGLE_SPAN) val_f = ANGLE_SPAN;
            ref_angle = val_f;
            printf("OK -> REF=%.1f\r\n", ref_angle);
         }
         else if(cmd_work[0] == 'K' && cmd_work[1] == 'P' && cmd_work[2] == '=')
         {
            kp_gain = parse_float_from(3);
            printf("OK -> KP=%.2f\r\n", kp_gain);
         }
         else if(cmd_work[0] == 'K' && cmd_work[1] == 'I' && cmd_work[2] == '=')
         {
            ki_gain = parse_float_from(3);
            printf("OK -> KI=%.2f\r\n", ki_gain);
         }
         else if(cmd_work[0] == 'K' && cmd_work[1] == 'D' && cmd_work[2] == '=')
         {
            kd_gain = parse_float_from(3);
            printf("OK -> KD=%.2f\r\n", kd_gain);
         }
         else
         {
            printf("BILINMEYEN: [%s]\r\n", cmd_work);
         }
      }

      // 2) FIXED 50 ms CLOSED-LOOP P / PI / PID UPDATE
      if(tick_50ms)
      {
         tick_50ms = 0;

         if(ctrl_active)
         {
            adc_val   = read_adc_avg();
            angle_val = adc_to_angle(adc_val);
            error_val = ref_angle - angle_val;

            // Derivative term (on measurement + low-pass filter)
            d_raw  = -(angle_val - prev_angle) / TS_SEC;
            d_filt = (0.7 * d_filt) + (0.3 * d_raw);
            prev_angle = angle_val;

            if(error_val > -DEADBAND_DEG && error_val < DEADBAND_DEG)
            {
               pwm_cmd = 0;
            }
            else
            {
               p_term = kp_gain * error_val;
               u_ctrl = p_term;

               // PI or PID: integral with anti-windup clamp
               if(ctrl_mode >= 1)
               {
                  i_term += ki_gain * error_val * TS_SEC;
                  if(i_term > (float)PWM_MAX)  i_term = (float)PWM_MAX;
                  if(i_term < -(float)PWM_MAX) i_term = -(float)PWM_MAX;
                  u_ctrl += i_term;
               }

               // PID: filtered derivative
               if(ctrl_mode == 2)
               {
                  d_term = kd_gain * d_filt;
                  u_ctrl += d_term;
               }

               if(u_ctrl > (float)PWM_MAX)  u_ctrl = (float)PWM_MAX;
               if(u_ctrl < -(float)PWM_MAX) u_ctrl = -(float)PWM_MAX;
               pwm_cmd = (signed int16)u_ctrl;
            }

            pwm_applied = motor_drive_safe(pwm_cmd, adc_val);

            // Real-time CSV log row
            printf("%Lu,%.1f,%lu,%.1f,%.1f,%ld,",
                   time_ms, ref_angle, adc_val, angle_val, error_val, pwm_applied);
            if(ctrl_mode == 0)      printf("P\r\n");
            else if(ctrl_mode == 1) printf("PI\r\n");
            else                    printf("PID\r\n");

            time_ms += TS_MS;
         }
      }
   }
}
