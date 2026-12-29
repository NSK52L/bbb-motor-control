#include <math.h>
#include <stdio.h>
#include <stdint.h>


// Configuration (all values in nanoseconds)
#define PWM_MIN_NS   2160000
#define PWM_MAX_NS 100000000
#define SCALE 65536LL  // LL suffix forces int64_t
int64_t KP = 0, KI = 0, KD = 0;
// Static variables maintain state between calls
static int64_t last_error = 0;
static int64_t integral = 0;
//float previousError = 0.0; // Previous error for derivative calculation
//float integral = 0.0; // Integral term

// Tableau de points (x, y)
#define N 50
int x_tab[N] = {47854,44938,42471,40144,37995,36393,34850,33034,31578,30305,29115,27896,26961,25971,25098,24221,23446,22777,22036,21476,20750,20154,19686,19099,18672,18171,17851,17346,16977,16526,16137,15872,15567,15304,14945,14674,14361,14054,13824,13557,13324,13088,12862,12648,12452,12278,12076,11896,11734,11613};
int y_tab[N] = {2160000,2320000,2480000,2640000,2800000,2960000,3120000,3280000,3440000,3600000,3760000,3920000,4080000,4240000,4400000,4560000,4720000,4880000,5040000,5200000,5360000,5520000,5680000,5840000,6000000,6160000,6320000,6480000,6640000,6800000,6960000,7120000,7280000,7440000,7600000,7760000,7920000,8080000,8240000,8400000,8560000,8720000,8880000,9040000,9200000,9360000,9520000,9680000,9840000,10000000};

int inter_lin(int x)
{

    for (int i = 0; i < N - 1; i++)
    {
        if (x <= x_tab[i] && x >= x_tab[i+1])
         {
            int x0 = x_tab[i];
            int x1 = x_tab[i+1];
            int y0 = y_tab[i];
            int y1 = y_tab[i+1];
			//printf("x0 est %d\n",x_tab[i]);
			//printf("y0 est %d\n",y_tab[i]);
            // Formule d'interpolation linéaire
            return (int)y0 + (x - x0) * (y1 - y0) / (x1 - x0);
        }

    }

    // Si x est en dehors du tableau
    //printf("x est hors des bornes du tableau.\n");
    return -1;
}

/*
 * PID controller for feedforward + feedback control.
 *
 * Inputs:
 *   desired = PWM reference (ns)
 *   actual  = measured-speed-equivalent PWM (ns), obtained with inter_lin()
 *   dt_ns   = control period in ns
 *
 * Return:
 *   SIGNED PWM correction (ns), not an absolute PWM duty value.
 *   Application calculates:
 *       pwm_command = desired + pid_update(desired, actual, dt_ns)
 *
 * The application must clamp the final command to the valid hardware PWM
 * range after adding this correction.
 */
int64_t pid_update(int64_t desired, int64_t actual, int64_t dt_ns)
{
    const int64_t correction_limit = PWM_MAX_NS - PWM_MIN_NS;
    const int64_t integral_limit = correction_limit * SCALE;

    int64_t error = desired - actual;

    /* Proportional term, fixed-point gains. */
    int64_t p = (KP * error) / SCALE;

    /* Integral term with symmetric anti-windup bounds. */
    if (dt_ns > 0)
        integral += (KI * error * dt_ns) / SCALE;

    if (integral > integral_limit)
        integral = integral_limit;
    else if (integral < -integral_limit)
        integral = -integral_limit;

    /* Derivative term. */
    int64_t d = (dt_ns > 0)
        ? (KD * (error - last_error)) / dt_ns
        : 0;

    last_error = error;

    /* Return a signed correction: it may be positive or negative. */
    int64_t correction = p + (integral / SCALE) + d;

    if (correction > correction_limit)
        correction = correction_limit;
    else if (correction < -correction_limit)
        correction = -correction_limit;

    return correction;
}

int64_t smc_update(int64_t desired, int64_t actual, int64_t dt_ns)
{
    // Paramètres du SMC
    const int64_t K_SMC = 50000;
    const int64_t LAMBDA = 90000;     // Gain de convergence (ajuster selon système)
    const int64_t ETA =  5000;          // Gain de robustesse (évite sensibilité au bruit)
    //const int64_t SCALE = 1000000;      // Pour le calcul en virgule fixe

    // Calcul de l'erreur et de la dérivée de l'erreur (différence de vitesse)
    int64_t error = desired - actual;
    int64_t error_dot = (dt_ns > 0) ? (error - last_error) * SCALE / dt_ns : 0;
    last_error = error;

    // Calcul de la surface de glissement s
    int64_t s = (LAMBDA * error + error_dot); // s = λ*e + ė

    // Fonction de signe robuste (saturation au lieu de signe pur pour éviter le "chattering")
    int64_t sign_s;
    if (s > ETA)
        sign_s = SCALE;
    else if (s < -ETA)
        sign_s = -SCALE;
    else
        sign_s = (s * SCALE) / ETA;

    // Commande robuste : u = -K * sign(s)
    int64_t u = -K_SMC * sign_s / SCALE;

    // Clamp dans les limites PWM
    if (u > PWM_MAX_NS) u = PWM_MAX_NS;
    else if (u < PWM_MIN_NS) u = PWM_MIN_NS;

    return u;
}


#define FILTER_COEFF    0.5          // Coefficient filtre dérivé (0 < coeff < 1)

// Variables d'état (statiques pour persistance entre appels)
static int64_t filtered_derivative = 0;

int64_t robust_pid_update(int64_t desired, int64_t actual, int64_t dt_ns)
{
	int64_t output = 0;
    // 1. Calcul de l'erreur (protégé contre les overflow)
    int64_t error =  desired - actual; 

    // 2. Terme Proportionnel (avec saturation intermédiaire)
    int64_t p_term = (KP * error) / SCALE;

    // 3. Terme Intégral (anti-windup avancé)
    
    integral += (KI * error * dt_ns);
    if (integral > (PWM_MAX_NS * SCALE)) integral = PWM_MAX_NS * SCALE;
    if (integral < (PWM_MIN_NS * SCALE)) integral = PWM_MIN_NS * SCALE;

    // Clamping de l'intégrale
    integral = (integral > (PWM_MAX_NS * SCALE)) ? (PWM_MAX_NS * SCALE) :
              (integral < (PWM_MIN_NS * SCALE)) ? (PWM_MIN_NS * SCALE) : integral;

    int64_t i_term = integral / SCALE;

    // 4. Terme Dérivé (filtré pour réduire le bruit)
    if (dt_ns > 0) {
        int64_t raw_derivative = (KD * (error - last_error)) / dt_ns;
        // Filtre passe-bas (1er ordre)
        filtered_derivative = (FILTER_COEFF * raw_derivative) + ((1 - FILTER_COEFF) * filtered_derivative);
    }
    last_error = error;

    // 5. Somme des termes (avec saturation progressive)
    output = p_term + i_term + filtered_derivative;

    // 6. Saturation douce (au lieu d'un clamping brutal)
    if (output > PWM_MAX_NS) {
        output = PWM_MAX_NS - (output - PWM_MAX_NS) / 2;  // Réduction progressive
    }
    else if (output < PWM_MIN_NS) {
        output = PWM_MIN_NS + (PWM_MIN_NS - output) / 2;
    }

    return output;
}

// Motor control function (using PWM for H-Bridge control)
int setMotorSpeed(int pwmDutyCycle,int pwmMin,int pwmMax)
 {
	// This function should set the PWM duty cycle for the H-Bridge.
	// For this example, the duty cycle value is expected to be between pwmMin and pwmMax.
	// Ensure the PWM duty cycle is within bounds (pwmMin-pwmMax)
	if (pwmDutyCycle < pwmMin) {pwmDutyCycle = pwmMin;printf("Motor PWM Min %d\n", pwmDutyCycle);}
	if (pwmDutyCycle > pwmMax) {pwmDutyCycle = pwmMax;printf("Motor PWM Max %d\n", pwmDutyCycle);}
	// For simulation purposes, just print the PWM duty cycle
	
	return pwmDutyCycle;

}



