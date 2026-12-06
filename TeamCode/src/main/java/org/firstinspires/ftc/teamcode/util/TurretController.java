package org.firstinspires.ftc.teamcode.util;


/**
 * Turret control system (second class in the same file, package-private).
 * Angles in deg, velocities in deg/s, accel in deg/s^2.
 *
 *   posPID : position error            -> velocity correction (deg/s)
 *   velCmd : refVel + posPID, clipped to +-MAX_VEL
 *   velPID : velCmd - measuredVel      -> power correction
 *   FF     : Ks*sign(velCmd) + Kv*velCmd + Ka*refAccel
 *   output : -(FF + velPID), scaled per servo by RATIO_RIGHT / RATIO_LEFT -> getRightPower() / getLeftPower()
 *
 * Multi-rotation: currentAngle is unwrapped, desiredMod is only known modulo 360.
 * Every equivalent angle (desiredMod + 360k) inside [0, RANGE] is considered and the closest one to
 * currentAngle is used. refVel/refAccel come from an unwrapped copy of desiredMod (no spike at 0/360).
 *
 * Constants.Turret needs: KS, KV, KA, POS_P, POS_D, VEL_P, VEL_I, VEL_D, VEL_I_LIMIT,
 *                         MAX_VEL, VEL_FILTER, FF_FILTER, STATIC_DEADBAND (+ existing RANGE)
 */
public class TurretController {
	private final SimplePID posPID = new SimplePID();
	private final SimplePID velPID = new SimplePID();

	private boolean hasHistory = false;
	private long lastTimeNs = 0;
	private double lastAngle = 0;
	private double measVel = 0;
	private double lastDesiredMod = 0;
	private double desiredUnwrapped = 0;
	private double refVel = 0;
	private double refAccel = 0;

	private boolean inDeadzone = false;
	private double target = 0;
	private double rightPower = 0;
	private double leftPower = 0;

	/**
	 * @param desiredMod   desired turret angle, local to MIN_ANGLE, wrapped to [0, 360)
	 * @param currentAngle current turret angle, local to MIN_ANGLE, UNWRAPPED
	 */
	public void update(double desiredMod, double currentAngle) {
		// ---------- timing ----------
		long now = System.nanoTime();
		double dt = hasHistory ? (now - lastTimeNs) * 1e-9 : 0;
		lastTimeNs = now;
		boolean dtValid = hasHistory && dt > 1e-4 && dt < 0.5;


		double lastDesiredUnwrapped = desiredUnwrapped;
		if (!hasHistory) {
			desiredUnwrapped = desiredMod;
			lastDesiredUnwrapped = desiredMod;
		} else {
			desiredUnwrapped += wrap180(desiredMod - lastDesiredMod);
		}
		lastDesiredMod = desiredMod;


		if (dtValid) {
			measVel = lpf(measVel, (currentAngle - lastAngle) / dt, Constants.Turret.VEL_FILTER);

			double lastRefVel = refVel;
			refVel = lpf(refVel, (desiredUnwrapped - lastDesiredUnwrapped) / dt, Constants.Turret.FF_FILTER);
			refAccel = lpf(refAccel, (refVel - lastRefVel) / dt, Constants.Turret.FF_FILTER);
		} else {
			measVel = 0;
			refVel = 0;
			refAccel = 0;
		}
		lastAngle = currentAngle;
		hasHistory = true;


		double range = Constants.Turret.RANGE;
		double best = Double.NaN;
		double bestDist = Double.MAX_VALUE;
		int kMin = (int) Math.floor((0 - desiredMod) / 360.0);
		int kMax = (int) Math.ceil((range - desiredMod) / 360.0);
		for (int k = kMin; k <= kMax; k++) {
			double cand = desiredMod + 360.0 * k;
			if (cand < 0 || cand > range) continue;
			double dist = Math.abs(cand - currentAngle);
			if (dist < bestDist) {
				bestDist = dist;
				best = cand;
			}
		}

		double ffVel = refVel;
		double ffAccel = refAccel;
		if (Double.isNaN(best)) {
			// unreachable: park at the angularly closest hard limit
			double distToMin = Math.abs(wrap180(desiredMod));
			double distToMax = Math.abs(wrap180(desiredMod - range));
			best = (distToMin <= distToMax) ? 0 : range;
			inDeadzone = true;
			ffVel = 0;
			ffAccel = 0;
		} else {
			inDeadzone = false;
		}
		target = best;


		double posCorr = posPID.calculate(target - currentAngle, dtValid ? dt : 0,
				Constants.Turret.POS_P, 0, Constants.Turret.POS_D, 0);

		double velCmd = clip(ffVel + posCorr, -Constants.Turret.MAX_VEL, Constants.Turret.MAX_VEL);

		double velFb = velPID.calculate(velCmd - measVel, dtValid ? dt : 0,
				Constants.Turret.VEL_P, Constants.Turret.VEL_I, Constants.Turret.VEL_D,
				Constants.Turret.VEL_I_LIMIT);

		double ks = Math.abs(velCmd) > Constants.Turret.STATIC_DEADBAND
				? Math.signum(velCmd) * Constants.Turret.KS : 0;
		double ff = ks + Constants.Turret.KV * velCmd + Constants.Turret.KA * ffAccel;


		// servo direction flip + left/right ratio scaling
		double calc = -(ff + velFb);
		double maxRatio = Math.max(Constants.Turret.RATIO_RIGHT, Constants.Turret.RATIO_LEFT);
		rightPower = clip(calc * (Constants.Turret.RATIO_RIGHT / maxRatio), -1, 1);
		leftPower = clip(calc * (Constants.Turret.RATIO_LEFT / maxRatio), -1, 1);
	}

	public double getRightPower() {
		return rightPower;
	}

	public double getLeftPower() {
		return leftPower;
	}

	public boolean inDeadzone() {
		return inDeadzone;
	}

	public double getTarget() {
		return target;
	}

	public double getMeasuredVelocity() {
		return measVel;
	}

	public void reset() {
		hasHistory = false;
		measVel = 0;
		refVel = 0;
		refAccel = 0;
		inDeadzone = false;
		posPID.reset();
		velPID.reset();
	}


	private static double clip(double v, double lo, double hi) {
		return Math.max(lo, Math.min(hi, v));
	}

	private static double lpf(double prev, double raw, double alpha) {
		return prev + clip(alpha, 0, 1) * (raw - prev);
	}

	private static double wrap180(double angle) {
		double a = angle % 360;
		if (a > 180) return a - 360;
		if (a < -180) return a + 360;
		return a;
	}

	private static class SimplePID {
		private double integral = 0;
		private double lastError = 0;
		private boolean hasLast = false;

		void reset() {
			integral = 0;
			lastError = 0;
			hasLast = false;
		}

		double calculate(double error, double dt, double kP, double kI, double kD, double integralLimit) {
			double d = 0;
			if (dt > 0) {
				if (hasLast) d = (error - lastError) / dt;
				if (kI != 0) {
					integral += error * dt;
					double maxI = Math.abs(integralLimit / kI);
					integral = clip(integral, -maxI, maxI);
				}
			}
			if (kI == 0) integral = 0;
			lastError = error;
			hasLast = dt > 0;
			return kP * error + kI * integral + kD * d;
		}
	}
}