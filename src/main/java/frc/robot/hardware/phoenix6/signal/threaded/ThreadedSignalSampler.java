package frc.robot.hardware.phoenix6.signal.threaded;

interface ThreadedSignalSampler {

	double captureValue();

	double captureTimestampSeconds(double batchTimestampSeconds);

}
