package frc.robot.hardware.phoenix6.signal.threaded;

import frc.robot.hardware.phoenix6.signal.SignalGetter;

interface ThreadedSignalSampler extends SignalGetter {

	default double captureValue(double phoenixTimeSeconds) {
		return getSignal().getValueAsDouble();
	}

	default double valueTimeSeconds(double sourceTimeSeconds, double frameTimeSeconds) {
		return sourceTimeSeconds;
	}

}
