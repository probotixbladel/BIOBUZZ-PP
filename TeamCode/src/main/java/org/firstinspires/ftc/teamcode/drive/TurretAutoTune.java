package org.firstinspires.ftc.teamcode.drive;


import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.util.TurretController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * NEW FILE (no merge conflicts).
 *   A = identify Ks / Kv / Ka / max speed (open loop)       X = apply identification results to Constants (live)
 *   Y = iterative closed-loop tuning of POS_P, VEL_P, VEL_I (needs A + X done first)
 *   B = abort (restores the best gains found so far)
 * The turret must be free to move through its whole range.
 */
@TeleOp(name = "Turret AutoTune", group = "Tuning")
public class TurretAutoTune extends LinearOpMode {
	@Override
	public void runOpMode() {
		// ComponentShell is only used inside Turret.update(), which the tuner never calls, so null is fine
		Turret turret = new Turret(hardwareMap, null);
		turret.enableTurret = false; // turret.update() is never called here

		TurretAutoTuner ident = new TurretAutoTuner(turret::getCurrentAngle, turret::setOpenLoopPower);
		TurretIterativeTuner iter = new TurretIterativeTuner(turret);

		telemetry.addLine("A = identify | X = apply identification | Y = iterative PID tuning | B = abort");
		telemetry.addLine("Turret must be free to move through its whole range!");
		telemetry.update();
		waitForStart();

		while (opModeIsActive()) {
			boolean busy = ident.isRunning() || iter.isRunning();
			if (gamepad1.a && !busy) ident.start();
			if (gamepad1.y && !busy) iter.start();
			if (gamepad1.b) {
				ident.abort();
				iter.abort();
			}
			if (gamepad1.x && ident.isDone()) ident.apply();

			ident.update();
			iter.update();

			if (iter.isActive()) iter.report(telemetry);
			else ident.report(telemetry);
			telemetry.update();
		}
		ident.abort();
		iter.abort();
	}
}

/**
 * Open-loop identification of the turret feedforward and top speed.
 *
 * Model:  u = Ks*sign(v) + Kv*v + Ka*a      (u = power, v in deg/s, a in deg/s^2)
 *
 *  1. Constant-power pulses (each level in both directions, bouncing between the two ends of the range).
 *     Steady-state velocity per pulse -> least squares fit  |u| = Ks + Kv*|v|   (intercept = Ks, slope = Kv).
 *  2. Time to reach 63.2% of the steady velocity = tau = Ka/Kv  ->  Ka = Kv*tau.
 *  3. Max speed: the last level is full power (1.0). If that pulse reached steady state its speed is used,
 *     otherwise the fit is extrapolated to u = 1:  vmax = (1 - Ks)/Kv.  MAX_VEL = maxVelMargin * vmax.
 *  4. Feedback gains are only starting points (velocity gain L = velLoopGain). The iterative tuner refines them.
 *
 * Convention (same as TurretController): positive power = turret angle increases.
 */
class TurretAutoTuner {
	// ---------------- config ----------------
	public double[] levels = {0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 1.0};
	public double edgeMargin = 15;       // deg kept clear of both ends of the range
	public double coastTime = 0.15;      // s, pulse is ended early by vel*coastTime so the turret can coast to a stop
	public double hardLimitSlack = 25;   // abort if the turret goes this far outside [0, RANGE]
	public double repoPower = 0.4;       // power used to drive to the start edge
	public double pulseMaxTime = 1.5;    // s
	public double restTime = 0.5;        // s
	public double minValidVel = 8;       // deg/s, a pulse slower than this is treated as "stuck on friction"
	public double velWindow = 0.02;      // s between velocity samples
	public double velAlpha = 0.5;        // velocity low-pass (1 = none)
	public double velLoopGain = 1.0;     // L = VEL_P / Kv for the starting velocity PID
	public double maxVelMargin = 0.85;   // MAX_VEL = margin * estimated top speed

	// ---------------- results ----------------
	public double ks, kv, ka, tau;
	public double velP, velI, velD, posP, posD;
	public double vmaxFit, vmaxMeasured, maxVel;
	public String message = "";

	public enum Phase {IDLE, REPOSITION, REST, PULSE, DONE, FAILED}

	private final DoubleSupplier angleSupplier;
	private final DoubleConsumer powerConsumer;

	private Phase phase = Phase.IDLE;
	private long phaseStartNs = 0;
	private int pulseIdx = 0;
	private int pulseDir = 1;
	private double range = 0;
	private double angle = 0;

	private long lastVelNs = 0;
	private double lastVelAngle = 0;
	private double vel = 0;

	// current pulse samples (velocity stored in the pulse's direction, so positive when moving)
	private final List<Double> sampT = new ArrayList<>();
	private final List<Double> sampV = new ArrayList<>();

	private final List<Double> fitX = new ArrayList<>(); // |steady velocity|
	private final List<Double> fitY = new ArrayList<>(); // |power|
	private final List<Double> taus = new ArrayList<>();
	private double peakSteady = 0;
	private boolean fullPowerValid = false;

	public TurretAutoTuner(DoubleSupplier angleSupplier, DoubleConsumer powerConsumer) {
		this.angleSupplier = angleSupplier;
		this.powerConsumer = powerConsumer;
	}

	// ---------------- control ----------------

	public void start() {
		range = Constants.Turret.RANGE;
		pulseIdx = 0;
		fitX.clear();
		fitY.clear();
		taus.clear();
		sampT.clear();
		sampV.clear();
		peakSteady = 0;
		fullPowerValid = false;
		vel = 0;
		lastVelNs = 0;
		message = "";
		pulseDir = 1;
		enter(Phase.REPOSITION);
	}

	public void abort() {
		powerConsumer.accept(0);
		phase = Phase.IDLE;
	}

	public boolean isRunning() {
		return phase == Phase.REPOSITION || phase == Phase.REST || phase == Phase.PULSE;
	}

	public boolean isDone() {
		return phase == Phase.DONE;
	}

	/** Writes the results into Constants.Turret (live only, copy the numbers into Constants.java to keep them). */
	public void apply() {
		if (phase != Phase.DONE) return;
		Constants.Turret.KS = ks;
		Constants.Turret.KV = kv;
		Constants.Turret.KA = ka;
		Constants.Turret.MAX_VEL = maxVel;
		Constants.Turret.VEL_P = velP;
		Constants.Turret.VEL_I = velI;
		Constants.Turret.VEL_D = velD;
		Constants.Turret.POS_P = posP;
		Constants.Turret.POS_D = posD;
		message = "Applied to Constants (live). Copy the numbers into Constants.java to keep them. Press Y to refine the PID.";
	}

	// ---------------- main loop ----------------

	public void update() {
		angle = angleSupplier.getAsDouble();
		boolean velUpdated = updateVelocity(angle, System.nanoTime());

		if (!isRunning()) return;

		if (angle < -hardLimitSlack || angle > range + hardLimitSlack) {
			fail("Turret left its range (angle " + round(angle) + "). Increase edgeMargin / coastTime or lower the levels.");
			return;
		}

		double t = (System.nanoTime() - phaseStartNs) * 1e-9;

		switch (phase) {
			case REPOSITION: {
				double edge = pulseDir > 0 ? edgeMargin : range - edgeMargin;
				boolean there = pulseDir > 0 ? angle <= edge : angle >= edge;
				if (there) {
					powerConsumer.accept(0);
					enter(Phase.REST);
				} else if (t > 6) {
					fail("Could not reach the start edge (is the turret blocked / is repoPower too low?)");
				} else {
					powerConsumer.accept(pulseDir > 0 ? -repoPower : repoPower);
				}
				break;
			}
			case REST: {
				powerConsumer.accept(0);
				if (t >= restTime) {
					sampT.clear();
					sampV.clear();
					enter(Phase.PULSE);
				}
				break;
			}
			case PULSE: {
				double level = levels[pulseIdx / 2];
				powerConsumer.accept(pulseDir * level);
				if (velUpdated) {
					sampT.add(t);
					sampV.add(vel * pulseDir);
				}
				double predicted = angle + vel * coastTime;
				boolean hitLimit = pulseDir > 0 ? predicted >= range - edgeMargin : predicted <= edgeMargin;
				if (hitLimit || t >= pulseMaxTime) {
					powerConsumer.accept(0);
					evaluatePulse(level);
					pulseIdx++;
					if (pulseIdx >= levels.length * 2) {
						finish();
					} else {
						pulseDir = (pulseIdx % 2 == 0) ? 1 : -1;
						enter(Phase.REPOSITION);
					}
				}
				break;
			}
			default:
				break;
		}
	}

	// ---------------- internals ----------------

	private void enter(Phase p) {
		phase = p;
		phaseStartNs = System.nanoTime();
	}

	private void fail(String msg) {
		powerConsumer.accept(0);
		message = msg;
		phase = Phase.FAILED;
	}

	/** @return true when a new velocity value was computed this call. */
	private boolean updateVelocity(double angle, long now) {
		if (lastVelNs == 0) {
			lastVelNs = now;
			lastVelAngle = angle;
			return false;
		}
		double dt = (now - lastVelNs) * 1e-9;
		if (dt < velWindow) return false;
		double raw = (angle - lastVelAngle) / dt;
		vel = velAlpha * raw + (1 - velAlpha) * vel;
		lastVelNs = now;
		lastVelAngle = angle;
		return true;
	}

	private void evaluatePulse(double level) {
		int n = sampV.size();
		if (n < 10) return;

		double tEnd = sampT.get(n - 1);
		double sumLast = 0, sumPrev = 0;
		int cntLast = 0, cntPrev = 0;
		for (int i = 0; i < n; i++) {
			double ti = sampT.get(i);
			if (ti >= tEnd * 0.75) {
				sumLast += sampV.get(i);
				cntLast++;
			} else if (ti >= tEnd * 0.5) {
				sumPrev += sampV.get(i);
				cntPrev++;
			}
		}
		if (cntLast < 3 || cntPrev < 3) return;
		double vLast = sumLast / cntLast;
		double vPrev = sumPrev / cntPrev;

		if (vLast < minValidVel) return;                         // stuck on friction
		if (Math.abs(vLast - vPrev) > 0.05 * vLast) return;      // not at steady state yet

		fitX.add(vLast);
		fitY.add(level);
		peakSteady = Math.max(peakSteady, vLast);
		if (level >= 0.99) fullPowerValid = true;

		// time to reach 63.2% of steady velocity (linear interpolation)
		double goal = 0.632 * vLast;
		for (int i = 1; i < n; i++) {
			if (sampV.get(i) >= goal) {
				double v0 = sampV.get(i - 1), v1 = sampV.get(i);
				double t0 = sampT.get(i - 1), t1 = sampT.get(i);
				double frac = (v1 - v0) > 1e-9 ? (goal - v0) / (v1 - v0) : 0;
				double t63 = t0 + frac * (t1 - t0);
				// remove the lag added by our own velocity estimate (window average + low-pass)
				double lag = velWindow * 0.5 + velWindow * (1 - velAlpha) / Math.max(velAlpha, 1e-3);
				taus.add(Math.max(t63 - lag, 0.005));
				break;
			}
		}
	}

	private void finish() {
		int n = fitX.size();
		if (n < 3) {
			fail("Only " + n + " valid pulses (need 3+). Lower the power levels, widen edgeMargin or check for blockage.");
			return;
		}

		double sx = 0, sy = 0, sxx = 0, sxy = 0;
		for (int i = 0; i < n; i++) {
			double x = fitX.get(i), y = fitY.get(i);
			sx += x;
			sy += y;
			sxx += x * x;
			sxy += x * y;
		}
		double denom = n * sxx - sx * sx;
		if (Math.abs(denom) < 1e-9) {
			fail("Velocities were all identical, cannot fit Kv. Use a wider spread of power levels.");
			return;
		}
		double slope = (n * sxy - sx * sy) / denom;
		double intercept = (sy - slope * sx) / n;
		if (slope <= 0) {
			fail("Fit gave Kv <= 0, data is bad (encoder direction / noise?).");
			return;
		}

		ks = Math.max(0, intercept);
		kv = slope;

		String note = "";
		if (taus.isEmpty()) {
			tau = 0.1; // fallback guess
			note = "No usable time-constant data, Ka/posP use a 0.1 s guess. ";
		} else {
			Collections.sort(taus);
			tau = taus.get(taus.size() / 2); // median
		}
		ka = kv * tau;

		// max speed
		vmaxFit = (1.0 - ks) / kv;
		vmaxMeasured = peakSteady;
		double basis = fullPowerValid ? vmaxMeasured : Math.max(vmaxFit, vmaxMeasured);
		maxVel = maxVelMargin * basis;
		if (!fullPowerValid) note += "Full-power pulse never reached steady state (range too short), max speed is extrapolated. ";

		// starting feedback gains
		velP = velLoopGain * kv;
		velI = 0;
		velD = 0;
		posP = (1 + velLoopGain) / (4 * Math.max(tau, 0.02));
		posD = 0;

		message = note + "Done with " + n + " valid pulses. Press X to apply live.";
		enter(Phase.DONE);
	}

	// ---------------- telemetry ----------------

	public void report(Telemetry telemetry) {
		telemetry.addData("[identify] phase", phase);
		telemetry.addData("pulse", Math.min(pulseIdx + 1, levels.length * 2) + " / " + (levels.length * 2));
		telemetry.addData("angle", round(angle));
		telemetry.addData("vel (deg/s)", round(vel));
		telemetry.addData("valid pulses", fitX.size());
		if (!message.isEmpty()) telemetry.addLine(message);
		if (phase == Phase.DONE) {
			telemetry.addLine("---- copy into Constants.Turret ----");
			telemetry.addData("KS", round(ks, 4));
			telemetry.addData("KV", round(kv, 6));
			telemetry.addData("KA", round(ka, 6));
			telemetry.addData("tau (s)", round(tau, 4));
			telemetry.addData("top speed fit / measured (deg/s)", round(vmaxFit) + " / " + round(vmaxMeasured));
			telemetry.addData("MAX_VEL", round(maxVel));
			telemetry.addData("VEL_P", round(velP, 6));
			telemetry.addData("POS_P", round(posP, 4));
		}
	}

	private static double round(double v) {
		return round(v, 2);
	}

	private static double round(double v, int digits) {
		double m = Math.pow(10, digits);
		return Math.round(v * m) / m;
	}
}

/**
 * Closed-loop iterative tuner. Runs the REAL TurretController (it reads its gains from Constants every loop)
 * on a repeatable test and hill-climbs POS_P, VEL_P and VEL_I:
 *
 *   trial   = SETTLE at the center -> TRACK a sine (2 periods, peak speed = trackFraction * MAX_VEL) -> HOLD at the center
 *   cost    = rms(error) + maxWeight*max|error| + jitterWeight*mean|d(power)| + holdWeight*mean|hold error|
 *   unstable trial (error flips sign too often, or error > 1.5 * amplitude) = rejected
 *
 *   Each sweep tries every parameter *(1+step) and /(1+step) and keeps a change only if the cost improves by
 *   more than minImprove. If a whole sweep brings nothing, step *= stepShrink. Stops when step < minStep
 *   or after maxTrials; the best gains found are written to Constants. The baseline is re-measured every
 *   sweep so battery / friction drift does not fool the search.
 *
 * Cost is in "degrees". Raise jitterWeight if the result is noisy/buzzing, lower it if it is too sluggish.
 */
class TurretIterativeTuner {
	// ---------------- config ----------------
	public double edgeMargin = 15;
	public double hardLimitSlack = 25;
	public double amplitude = 30;        // deg, sine amplitude (shrunk automatically if the range is small)
	public double trackFraction = 0.5;   // sine peak speed as a fraction of MAX_VEL
	public double settleTime = 1.0;      // s
	public double holdTime = 1.0;        // s
	public double step0 = 0.5;           // initial relative step
	public double minStep = 0.06;
	public double stepShrink = 0.6;
	public double minImprove = 0.03;     // a change must beat the best cost by 3%
	public int maxTrials = 60;
	public int maxFlips = 10;
	public double maxWeight = 0.25;
	public double jitterWeight = 40;
	public double holdWeight = 2;

	public enum Phase {IDLE, SETTLE, TRACK, HOLD, DONE, FAILED}

	public String message = "";
	public double bestCost = Double.NaN;
	public double lastCost = Double.NaN;
	public int trialCount = 0;

	private static final String[] NAMES = {"POS_P", "VEL_P", "VEL_I"};

	private final Turret turret;
	private final TurretController controller = new TurretController();

	private Phase phase = Phase.IDLE;
	private long phaseStartNs = 0;
	private double range, center, amp, freq, trackTime, angle;

	// search state
	private double[] best = null;
	private double[] cand = null;
	private boolean baseline = true;
	private boolean needBaseline = true;
	private boolean sweepImproved = false;
	private int p = 0, d = 0, baselineFails = 0;
	private double step = 0;

	// trial stats
	private double sumSq, maxAbs, sumHold, jitterSum, lastU;
	private int nTrack, nHold, jitterN, flips, lastSign;
	private long lastJitterNs;

	public TurretIterativeTuner(Turret turret) {
		this.turret = turret;
	}

	// ---------------- control ----------------

	public void start() {
		if (Constants.Turret.MAX_VEL <= 0 || Constants.Turret.KV <= 0) {
			fail("Run the identification first (A), then press X to apply it (needs KV and MAX_VEL).");
			return;
		}
		range = Constants.Turret.RANGE;
		double top = Math.min(range, 359) - edgeMargin;
		double bottom = edgeMargin;
		center = (top + bottom) / 2;
		amp = Math.min(amplitude, (top - bottom) / 2);
		if (amp < 5) {
			fail("Range too small for a tracking test (amplitude < 5 deg). Reduce edgeMargin.");
			return;
		}
		double peakVel = trackFraction * Constants.Turret.MAX_VEL;
		freq = clip(peakVel / (2 * Math.PI * amp), 0.2, 1.0);
		trackTime = 2.0 / freq;

		best = new double[]{Constants.Turret.POS_P, Constants.Turret.VEL_P, Constants.Turret.VEL_I};
		if (best[0] <= 0) best[0] = 5.0;
		if (best[1] <= 0) best[1] = Constants.Turret.KV;

		step = step0;
		p = 0;
		d = 0;
		sweepImproved = false;
		needBaseline = true;
		baselineFails = 0;
		trialCount = 0;
		bestCost = Double.NaN;
		lastCost = Double.NaN;
		message = "";
		nextTrial();
	}

	public void abort() {
		stopMotors();
		if (best != null && isActive()) applyGains(best);
		phase = Phase.IDLE;
	}

	public boolean isRunning() {
		return phase == Phase.SETTLE || phase == Phase.TRACK || phase == Phase.HOLD;
	}

	/** True while running or when it has something to show (done / failed). */
	public boolean isActive() {
		return phase != Phase.IDLE;
	}

	// ---------------- main loop ----------------

	public void update() {
		if (!isRunning()) return;

		angle = turret.getCurrentAngle();
		if (angle < -hardLimitSlack || angle > range + hardLimitSlack) {
			fail("Turret left its range (angle " + Math.round(angle) + "). Gains too aggressive? Best so far restored.");
			if (best != null) applyGains(best);
			return;
		}

		long now = System.nanoTime();
		double t = (now - phaseStartNs) * 1e-9;

		double desired = center;
		if (phase == Phase.TRACK) desired = center + amp * Math.sin(2 * Math.PI * freq * t);

		controller.update(desired, angle);
		turret.turretRight.setPower(controller.getRightPower());
		turret.turretLeft.setPower(controller.getLeftPower());

		if (phase == Phase.TRACK || phase == Phase.HOLD) {
			record(controller.getTarget() - angle, now, t);
		}

		if (phase == Phase.SETTLE && t >= settleTime) {
			enter(Phase.TRACK);
		} else if (phase == Phase.TRACK && t >= trackTime) {
			enter(Phase.HOLD);
		} else if (phase == Phase.HOLD && t >= holdTime) {
			completeTrial();
		}
	}

	// ---------------- trial handling ----------------

	private void beginTrial() {
		controller.reset();
		sumSq = 0;
		maxAbs = 0;
		sumHold = 0;
		jitterSum = 0;
		lastU = 0;
		nTrack = 0;
		nHold = 0;
		jitterN = 0;
		flips = 0;
		lastSign = 0;
		lastJitterNs = 0;
		enter(Phase.SETTLE);
	}

	private void record(double err, long now, double t) {
		double a = Math.abs(err);
		if (phase == Phase.TRACK) {
			sumSq += err * err;
			nTrack++;
			maxAbs = Math.max(maxAbs, a);
		} else if (t >= holdTime * 0.5) {
			sumHold += a;
			nHold++;
		}

		int s = err > 2 ? 1 : (err < -2 ? -1 : 0);
		if (s != 0) {
			if (lastSign != 0 && s != lastSign) flips++;
			lastSign = s;
		}

		if (now - lastJitterNs >= 10_000_000L) {
			double u = controller.getRightPower();
			if (lastJitterNs != 0) {
				jitterSum += Math.abs(u - lastU);
				jitterN++;
			}
			lastU = u;
			lastJitterNs = now;
		}
	}

	private void completeTrial() {
		double rms = nTrack > 0 ? Math.sqrt(sumSq / nTrack) : 1e9;
		double hold = nHold > 0 ? sumHold / nHold : 1e9;
		double jitter = jitterN > 0 ? jitterSum / jitterN : 0;
		boolean unstable = flips > maxFlips || maxAbs > amp * 1.5;
		double cost = rms + maxWeight * maxAbs + jitterWeight * jitter + holdWeight * hold;
		lastCost = unstable ? Double.POSITIVE_INFINITY : cost;
		finishTrial(lastCost, unstable);
	}

	private void finishTrial(double cost, boolean unstable) {
		trialCount++;
		if (baseline) {
			if (unstable) {
				baselineFails++;
				if (baselineFails > 3) {
					fail("Even after halving the gains 3 times the turret is unstable. Check Ks/Kv/Ka and the encoder.");
					return;
				}
				for (int i = 0; i < best.length; i++) best[i] *= 0.5; // back off and re-measure
			} else {
				bestCost = cost;
				needBaseline = false;
			}
		} else {
			if (!unstable && cost < bestCost * (1 - minImprove)) {
				best = cand.clone();
				bestCost = cost;
				sweepImproved = true;
				d = 1;      // accepted: skip the opposite direction, go to the next parameter
			}
			advance();
			if (phase == Phase.DONE) return;
		}
		nextTrial();
	}

	private void advance() {
		d++;
		if (d > 1) {
			d = 0;
			p++;
			if (p >= best.length) {
				p = 0;
				if (!sweepImproved) {
					step *= stepShrink;
					if (step < minStep) {
						finishAll("Converged.");
						return;
					}
				}
				sweepImproved = false;
				needBaseline = true;
			}
		}
	}

	private void nextTrial() {
		while (true) {
			if (trialCount >= maxTrials) {
				finishAll("Reached max trials.");
				return;
			}
			if (needBaseline) {
				cand = best.clone();
				baseline = true;
				break;
			}
			cand = best.clone();
			double v = best[p];
			if (v <= 1e-9) {
				if (d == 1) {          // a zero gain has no "down" direction
					advance();
					if (phase == Phase.DONE) return;
					continue;
				}
				cand[p] = seed(p);
			} else {
				cand[p] = (d == 0) ? v * (1 + step) : v / (1 + step);
			}
			baseline = false;
			break;
		}
		applyGains(cand);
		beginTrial();
	}

	private double seed(int idx) {
		if (idx == 0) return 5.0;
		if (idx == 1) return Constants.Turret.KV;
		return 0.5 * best[1]; // VEL_I
	}

	private void applyGains(double[] g) {
		Constants.Turret.POS_P = g[0];
		Constants.Turret.VEL_P = g[1];
		Constants.Turret.VEL_I = g[2];
	}

	private void finishAll(String why) {
		stopMotors();
		applyGains(best);
		message = why + " Best gains applied live, copy them into Constants.java.";
		phase = Phase.DONE;
	}

	private void fail(String msg) {
		stopMotors();
		message = msg;
		phase = Phase.FAILED;
	}

	private void stopMotors() {
		turret.turretRight.setPower(0);
		turret.turretLeft.setPower(0);
	}

	private void enter(Phase ph) {
		phase = ph;
		phaseStartNs = System.nanoTime();
	}

	private static double clip(double v, double lo, double hi) {
		return Math.max(lo, Math.min(hi, v));
	}

	// ---------------- telemetry ----------------

	public void report(Telemetry telemetry) {
		telemetry.addData("[iterative] phase", phase);
		telemetry.addData("trial", trialCount + " / " + maxTrials + (baseline ? " (baseline)" : " (testing " + NAMES[Math.min(p, 2)] + (d == 0 ? " up)" : " down)")));
		telemetry.addData("step", Math.round(step * 1000) / 1000.0);
		telemetry.addData("best cost / last cost", Math.round(bestCost * 100) / 100.0 + " / " + Math.round(lastCost * 100) / 100.0);
		if (best != null) {
			telemetry.addData("best POS_P", best[0]);
			telemetry.addData("best VEL_P", best[1]);
			telemetry.addData("best VEL_I", best[2]);
		}
		if (!message.isEmpty()) telemetry.addLine(message);
	}
}