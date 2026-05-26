#include "VehicleModel/VehicleModelInterface.hpp"
 
#include "transform.hpp"

class VehicleModelT26 : public IVehicleModel
{
 
public:
    VehicleModelT26()
    {
        this->position         = Eigen::Vector3d(0.0, 0.0, 0.0);
        this->orientation      = Eigen::Vector3d(0.0, 0.0, 0.0);
        this->velocity         = Eigen::Vector3d(0.0, 0.0, 0.0);
        this->angularVelocity  = Eigen::Vector3d(0.0, 0.0, 0.0);
        this->acceleration     = Eigen::Vector3d(0.0, 0.0, 0.0);
 
        this->torques           = { 0.0, 0.0, 0.0, 0.0 };
        this->steeringAngles    = { 0.0, 0.0, 0.0, 0.0 };
        this->wheelOrientations = { 0.0, 0.0, 0.0, 0.0 };
        this->wheelspeeds       = { 0.0, 0.0, 0.0, 0.0 };
    }
 
    // -------------------------------------------------------------------------
    // Config
    // -------------------------------------------------------------------------
    bool readConfig(ConfigElement& config)
    {
        auto configModel = config["simple_bicycle_model"];
 
        configModel["kinematics"].getElement<double>(&this->lf, "lf");
        configModel["kinematics"].getElement<double>(&this->lr, "lr");
        configModel["kinematics"].getElement<double>(&this->sf, "sf");
        configModel["kinematics"].getElement<double>(&this->sr, "sr");
 
        configModel["tire"].getElement<double>(&this->Blat, "Blat");
        configModel["tire"].getElement<double>(&this->Clat, "Clat");
        configModel["tire"].getElement<double>(&this->Dlat, "Dlat");
        configModel["tire"].getElement<double>(&this->Elat, "Elat");
 
        configModel["aero"].getElement<double>(&this->cla,      "cla");
        configModel["aero"].getElement<double>(&this->cda,      "cda");
        configModel["aero"].getElement<double>(&this->aeroArea, "aeroArea");
 
        configModel.getElement<double>(&this->m,           "m");
        configModel.getElement<double>(&this->Izz,         "Izz");
        configModel.getElement<double>(&this->wheelRadius, "wheelRadius");
 
        // Single gear ratio — both motors are identical
        configModel.getElement<double>(&this->gearRatio, "gearRatio");
 
        configModel.getElement<double>(&this->innerSteeringRatio,   "innerSteeringRatio");
        configModel.getElement<double>(&this->outerSteeringRatio,   "outerSteeringRatio");
        configModel.getElement<double>(&this->nominalVoltageTS,     "nominalVoltageTS");
        configModel.getElement<double>(&this->powerGroundForce,     "powerGroundForce");
        configModel.getElement<double>(&this->powertrainEfficiency, "powertrainEfficiency");
 
        // Throttle → torque parameters
        configModel["powertrain"].getElement<double>(&this->maxMotorTorque,          "maxMotorTorque");
        configModel["powertrain"].getElement<double>(&this->maxPower,                "maxPower");
        configModel["powertrain"].getElement<double>(&this->absoluteMotorTorqueLimit,"absoluteMotorTorqueLimit");
        configModel["powertrain"].getElement<double>(&this->Kt,                      "Kt");
        configModel["powertrain"].getElement<double>(&this->maxPhaseCurrent,         "maxPhaseCurrent");
 
        // Torque vectoring parameters
        configModel["torqueVectoring"].getElement<double>(&this->tvGain,           "tvGain");
        configModel["torqueVectoring"].getElement<double>(&this->maxSteeringAngle, "maxSteeringAngle");
 
        return true;
    }
 
    // -------------------------------------------------------------------------
    // Getters
    // -------------------------------------------------------------------------
    Eigen::Vector3d getPosition()            { return this->position; }
    Eigen::Vector3d getOrientation()         { return this->orientation; }
    Eigen::Vector3d getVelocity()            { return this->velocity; }
    Eigen::Vector3d getAcceleration()        { return this->acceleration; }
    Eigen::Vector3d getAngularVelocity()     { return this->angularVelocity; }
    Eigen::Vector3d getAngularAcceleration() { return this->angularAcceleration; }
    Wheels getSteeringAngles()               { return this->steeringAngles; }
    Wheels getWheelspeeds()                  { return this->wheelspeeds; }
    Wheels getWheelOrientations()            { return this->wheelOrientations; }
    Wheels getTorques()                      { return this->torques; }
 
    double getSteeringWheelAngle()
    {
        return (this->steeringAngles.FL > 0) ? this->steeringAngles.FL / this->innerSteeringRatio
                                             : this->steeringAngles.FL / this->outerSteeringRatio;
    }
 
    double getVoltageTS() { return this->nominalVoltageTS; }
 
    double getCurrentTS()
    {
        // Current per motor = Torque / Kt  (from motor torque constant)
        // Left motor drives FL + RL — average their torques
        // Right motor drives FR + RR — average their torques
        double T_left  = 0.5 * (this->torques.FL + this->torques.RL);
        double T_right = 0.5 * (this->torques.FR + this->torques.RR);
 
        double I_left  = T_left  / this->Kt;   // A drawn by left motor
        double I_right = T_right / this->Kt;   // A drawn by right motor
        double I_total = (I_left + I_right) / this->powertrainEfficiency;
 
        return I_total;   // total DC bus current (A)
    }
 
    std::array<Eigen::Vector3d, 4> getWheelPositions()
    {
        auto rotMat = eulerAnglesToRotMat(this->orientation).transpose();
        Eigen::Vector3d FL = rotMat * Eigen::Vector3d( this->lf,  this->sf * 0.5, 0.0) + this->position;
        Eigen::Vector3d FR = rotMat * Eigen::Vector3d( this->lf, -this->sf * 0.5, 0.0) + this->position;
        Eigen::Vector3d RL = rotMat * Eigen::Vector3d(-this->lr,  this->sr * 0.5, 0.0) + this->position;
        Eigen::Vector3d RR = rotMat * Eigen::Vector3d(-this->lr, -this->sr * 0.5, 0.0) + this->position;
        return { FL, FR, RL, RR };
    }
 
    // -------------------------------------------------------------------------
    // Setters
    // -------------------------------------------------------------------------
    void setTorques(Wheels in)             { this->torques = in; }
    void setRpmSetpoints(Wheels in)        { this->rpmSetpoints = in; }
    void setMaxTorques(Wheels in)
    {
        // Bridge sends acc_cmd [0,1] on all four wheels.
        // Treat FL as the throttle — full pipeline runs in forwardIntegrate().
        this->throttle = std::max(0.0, std::min(1.0, in.FL));
    }
    void setMinTorques(Wheels in)          { this->minTorques = in; }
    void setPowerGroundSetpoint(double in) { this->powerGroundSetpoint = std::min(std::max(in, 0.0), 1.0); }
    void setThrottle(double in)            { this->throttle = std::max(0.0, std::min(1.0, in)); }
 
    void setSteeringSetpointFront(double in) { setSteeringFront(in); }
    void setSteeringSetpointRear(double /*in*/) { /* not used */ }
 
    void setSteeringFront(double in)
    {
        if (in > 0)
        {
            this->steeringAngles.FL = this->innerSteeringRatio * in;
            this->steeringAngles.FR = this->outerSteeringRatio * in;
        }
        else
        {
            this->steeringAngles.FL = this->outerSteeringRatio * in;
            this->steeringAngles.FR = this->innerSteeringRatio * in;
        }
    }
 
    void setPosition(Eigen::Vector3d position)       { this->position = position; }
    void setOrientation(Eigen::Vector3d orientation) { this->orientation = orientation; }
 
    // -------------------------------------------------------------------------
    // Throttle → Torque + TV
    // -------------------------------------------------------------------------
    void throttleToTorque()
    {
        // Step 1 — raw demand
        double T_demand = this->throttle * this->maxMotorTorque;
 
        // Step 2 — power limit per side
        // Left side: average of FL + RL wheelspeeds
        double avgRpmLeft  = 0.5 * (this->wheelspeeds.FL + this->wheelspeeds.RL);
        double avgRpmRight = 0.5 * (this->wheelspeeds.FR + this->wheelspeeds.RR);
 
        double omegaLeft  = avgRpmLeft  * 2.0 * M_PI / 60.0 * this->gearRatio;
        double omegaRight = avgRpmRight * 2.0 * M_PI / 60.0 * this->gearRatio;
 
        const double minOmega = 1.0;  // rad/s — below this, full torque available
        double T_power_left   = (omegaLeft  > minOmega) ? (this->maxPower / omegaLeft)  : this->maxMotorTorque;
        double T_power_right  = (omegaRight > minOmega) ? (this->maxPower / omegaRight) : this->maxMotorTorque;
 
        // Current limit: T_max = Kt * maxPhaseCurrent
        // Motor cannot produce more torque than this regardless of speed.
        // Update maxPhaseCurrent in YAML when you have the motor datasheet value.
        double T_current_max = this->Kt * this->maxPhaseCurrent;
 
        // Most restrictive limit wins: power, current, or raw demand
        double T_left_limited  = std::min({T_demand, T_power_left,  T_current_max});
        double T_right_limited = std::min({T_demand, T_power_right, T_current_max});
 
        // Step 3 — torque vectoring left/right
        // delta = average front steering angle (rad)
        double delta       = 0.5 * (this->steeringAngles.FL + this->steeringAngles.FR);
        double maxDeltaRad = this->maxSteeringAngle * M_PI / 180.0;
        double normalized  = std::max(-1.0, std::min(1.0, delta / maxDeltaRad));
        double factor      = this->tvGain * normalized;
 
        // Left motor gets more torque when turning right (factor > 0)
        // Right motor gets more torque when turning left (factor < 0)
        double T_left  = T_left_limited  * (1.0 + factor);
        double T_right = T_right_limited * (1.0 - factor);
 
        // Step 4 — clamp to absolute hardware limit
        auto clamp = [&](double t) {
            return std::max(0.0, std::min(this->absoluteMotorTorqueLimit, t));
        };
 
        // Left motor drives FL + RL equally
        // Right motor drives FR + RR equally
        this->maxTorques.FL = clamp(T_left);
        this->maxTorques.RL = clamp(T_left);
        this->maxTorques.FR = clamp(T_right);
        this->maxTorques.RR = clamp(T_right);
    }
 
    // -------------------------------------------------------------------------
    // Dynamics
    // -------------------------------------------------------------------------
    double processSlipAngleLat(double alpha)
    {
        return std::sin(Clat * std::atan(Blat * alpha - Elat * (Blat * alpha - std::atan(Blat * alpha))));
    }
 
    Eigen::Vector3d getDynamicStates(double dt, Wheels frictionCoefficients)
    {
        double l  = this->lr + this->lf;
        double vx = this->velocity.x();
 
        // Aero
        double F_aero_downforce = 0.5 * 1.29 * this->aeroArea * this->cla * (vx * vx)
                                  + this->powerGroundSetpoint * this->powerGroundForce;
        double F_aero_drag = 0.5 * 1.29 * this->aeroArea * this->cda * (vx * vx);
 
        double g = 9.81;
        double steeringFront = 0.5 * (this->steeringAngles.FL + this->steeringAngles.FR);
 
        // Normal forces
        double Fz_Front = std::max(0.0, (m * g * this->lr / l) + (F_aero_downforce * 0.5));
        double Fz_Rear  = std::max(0.0, (m * g * this->lf / l) + (F_aero_downforce * 0.5));
 
        Eigen::Vector3d vCog  = this->velocity;
        Eigen::Vector3d omega = this->angularVelocity;
 
        Eigen::Vector3d rFL = Eigen::Vector3d( lf,  0.5 * sf, 0.0);
        Eigen::Vector3d rFR = Eigen::Vector3d( lf, -0.5 * sf, 0.0);
        Eigen::Vector3d rRL = Eigen::Vector3d(-lr,  0.5 * sr, 0.0);
        Eigen::Vector3d rRR = Eigen::Vector3d(-lr, -0.5 * sr, 0.0);
 
        Eigen::Vector3d vFL = vCog + omega.cross(rFL);
        Eigen::Vector3d vFR = vCog + omega.cross(rFR);
        Eigen::Vector3d vRL = vCog + omega.cross(rRL);
        Eigen::Vector3d vRR = vCog + omega.cross(rRR);
 
        Eigen::Vector3d vFront = vCog + omega.cross(Eigen::Vector3d( lf, 0.0, 0.0));
        Eigen::Vector3d vRear  = vCog + omega.cross(Eigen::Vector3d(-lr, 0.0, 0.0));
 
        double rpm2ms = this->wheelRadius * 2.0 * M_PI / (this->gearRatio * 60.0);
 
        bool stillstand = (vCog.norm() < 0.1) && (std::abs(omega.z()) < 0.001);
 
        const double eps  = 1e-5;
        double kappaFront = stillstand ? 0.0
            : std::atan2(vFront.y(), std::max(std::abs(vFront.x()), eps)) - steeringFront;
        double kappaRear  = stillstand ? 0.0
            : std::atan2(vRear.y(),  std::max(std::abs(vRear.x()),  eps));
 
        // Longitudinal forces
        // Left motor: FL + RL have same torque
        // Right motor: FR + RR have same torque
        double Fx_FL = this->gearRatio * this->torques.FL / this->wheelRadius;
        double Fx_FR = this->gearRatio * this->torques.FR / this->wheelRadius;
        double Fx_RL = this->gearRatio * this->torques.RL / this->wheelRadius;
        double Fx_RR = this->gearRatio * this->torques.RR / this->wheelRadius;
 
        double activeLeft  = (((this->torques.FL + this->torques.RL) > 0.5) || (vCog.x() > 0.3)) ? 1.0 : 0.0;
        double activeRight = (((this->torques.FR + this->torques.RR) > 0.5) || (vCog.x() > 0.3)) ? 1.0 : 0.0;
        Fx_FL *= activeLeft;
        Fx_RL *= activeLeft;
        Fx_FR *= activeRight;
        Fx_RR *= activeRight;
 
        // Lateral forces — Pacejka per axle
        double Dlat_Front = 0.5 * (frictionCoefficients.FL + frictionCoefficients.FR) * this->Dlat * Fz_Front;
        double Dlat_Rear  = 0.5 * (frictionCoefficients.RL + frictionCoefficients.RR) * this->Dlat * Fz_Rear;
 
        double Fy_Front = Dlat_Front * processSlipAngleLat(kappaFront);
        double Fy_Rear  = Dlat_Rear  * processSlipAngleLat(kappaRear);
 
        // Wheelspeeds
        this->wheelspeeds.FL = vFL.x() / rpm2ms;
        this->wheelspeeds.FR = vFR.x() / rpm2ms;
        this->wheelspeeds.RL = vRL.x() / rpm2ms;
        this->wheelspeeds.RR = vRR.x() / rpm2ms;
 
        // Accelerations
        double axTires = (  std::cos(this->steeringAngles.FL) * Fx_FL
                          + std::cos(this->steeringAngles.FR) * Fx_FR
                          + Fx_RL + Fx_RR
                          - std::sin(steeringFront) * Fy_Front) / m;
        double axModel = axTires - F_aero_drag / m;
 
        double ayTires = (  std::sin(this->steeringAngles.FL) * Fx_FL
                          + std::sin(this->steeringAngles.FR) * Fx_FR
                          + std::cos(steeringFront) * Fy_Front
                          + Fy_Rear) / m;
        double ayModel = ayTires;
 
        // Yaw moment
        // Left/right Fx asymmetry from TV creates yaw moment at both axles
        double rdotFx =
            // Front axle left-right asymmetry
              0.5 * this->sf * (-Fx_FL * std::cos(this->steeringAngles.FL) + Fx_FR * std::cos(this->steeringAngles.FR))
            + this->lf      * ( Fx_FL * std::sin(this->steeringAngles.FL)  + Fx_FR * std::sin(this->steeringAngles.FR))
            // Rear axle left-right asymmetry (main TV yaw moment)
            + 0.5 * this->sr * (Fx_RR - Fx_RL);
 
        double rdotFy = this->lf * (Fy_Front * std::cos(steeringFront)) - this->lr * Fy_Rear;
        double rdot   = (1.0 / this->Izz) * (rdotFx + rdotFy);
 
        return Eigen::Vector3d(axModel, ayModel, rdot);
    }
 
    void forwardIntegrate(double dt, Wheels frictionCoefficients)
    {
        Eigen::Vector3d friction(
            std::min(200.0, 2000.0 * std::abs(this->velocity.x())),
            std::min(200.0, 2000.0 * std::abs(this->velocity.y())),
            std::min(200.0, 2000.0 * std::abs(this->velocity.z())));
        friction[0] = (this->velocity.x() > 0) ? friction.x() : -friction.x();
        friction[1] = (this->velocity.y() > 0) ? friction.y() : -friction.y();
        friction[2] = (this->velocity.z() > 0) ? friction.z() : -friction.z();
 
        Eigen::AngleAxisd yawAngle(this->orientation.z(), Eigen::Vector3d::UnitZ());
        this->position += (yawAngle.matrix() * this->velocity) * dt;
 
        // Full pipeline:
        // 1. throttle → torque demand → power limit → TV split → maxTorques
        throttleToTorque();
        // 2. activate torques
        this->torques = this->maxTorques;
 
        Eigen::Vector3d xdotdyn = getDynamicStates(dt, frictionCoefficients);
 
        this->orientation         += Eigen::Vector3d(0.0, 0.0, dt * this->angularVelocity.z());
        this->acceleration         = Eigen::Vector3d(xdotdyn[0] - friction.x() / m, xdotdyn[1], 0.0);
        this->angularAcceleration  = Eigen::Vector3d(0.0, 0.0, xdotdyn[2]);
        this->angularVelocity     += Eigen::Vector3d(0.0, 0.0, xdotdyn[2] * dt);
        this->velocity            += dt * (this->acceleration - this->angularVelocity.cross(this->velocity));
 
        auto integrateAngle = [&](double angle, double rpm) {
            return std::fmod(angle + (rpm / (60.0 * this->gearRatio)) * dt * 2.0 * M_PI, 2.0 * M_PI);
        };
        this->wheelOrientations.FL = integrateAngle(this->wheelOrientations.FL, this->wheelspeeds.FL);
        this->wheelOrientations.FR = integrateAngle(this->wheelOrientations.FR, this->wheelspeeds.FR);
        this->wheelOrientations.RL = integrateAngle(this->wheelOrientations.RL, this->wheelspeeds.RL);
        this->wheelOrientations.RR = integrateAngle(this->wheelOrientations.RR, this->wheelspeeds.RR);
    }

private:
    // Kinematics
    double lf = 0.72;
    double lr = 0.72;
    double sf = 1.48;
    double sr = 1.48;

    // Pacejka
    double Blat = 9.63;
    double Clat = -1.39;
    double Dlat = 1.6;
    double Elat = 1.0;

    // Aero
    double cla      = 3.7;
    double cda      = 1.1;
    double aeroArea = 1;

    // Inertia
    double m   = 250.0;
    double Izz = 111.0;

    // Powertrain
    double wheelRadius = 0.206;
    double gearRatio = 14.73;

    // Steering
    double innerSteeringRatio = 0.25666;
    double outerSteeringRatio = 0.17266;

    // Electrical
    double nominalVoltageTS     = 550.0;
    double powertrainEfficiency = 0.95;

    // Active aero
    double powerGroundSetpoint = 0.0;
    double powerGroundForce    = 700.0;

    // Throttle → Torque parameters
    double maxMotorTorque  = 100.0;   // Nm  — peak torque per motor shaft
    double maxPower        = 75000.0; // W   — FS power limit (80 kW total)
    double absoluteMotorTorqueLimit = 120.0;    // Nm  — hardware hard limit
    double Kt                       = 0.492;    // Nm/A — motor torque constant
    double maxPhaseCurrent          = 999.0;    // A   — set from datasheet when kno

    // Throttle input [0, 1] — set each step via setThrottle()
    double throttle = 1.0;

    // Torque vectoring
    double tvGain           = 0.3;
    double maxSteeringAngle = 30.0;

    // Controller inputs
    Wheels minTorques   = { 0.0, 0.0, 0.0, 0.0 };
    Wheels maxTorques   = { 0.0, 0.0, 0.0, 0.0 };
    Wheels rpmSetpoints = { 0.0, 0.0, 0.0, 0.0 };
    Wheels currentFx    = { 0.0, 0.0, 0.0, 0.0 };
    Wheels currentFy    = { 0.0, 0.0, 0.0, 0.0 };
};