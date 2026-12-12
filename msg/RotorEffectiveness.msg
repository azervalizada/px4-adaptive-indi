# Online estimate of each rotor's effectiveness (1 = healthy, 0 = no thrust),
# published by rotor_effectiveness_estimator.

uint64 timestamp                # time since system start (microseconds)
uint64 timestamp_sample         # timestamp of the gyro sample of the last update

float32[4] effectiveness        # estimated effectiveness eta per motor, PX4 motor order
float32[4] variance             # diagonal of the RLS covariance
float32 innovation_test_ratio   # low-passed normalized innovation squared (about 4 when the model fits)
uint16 reset_count              # covariance resets triggered by the change detector
bool active                     # estimator running (armed and airborne)
