# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Reference USBL acoustic positioning and USV placement utilities."""

import numpy as np


def calcnegdetJ_USV(pos_usv, pos_auv):
    """Return the negative positioning information determinant."""
    pos_usv_3d = np.zeros(3)
    pos_usv_3d[:2] = pos_usv
    pos_usv = pos_usv_3d

    distance = np.zeros(pos_auv.shape[0])
    horizontal_distance = np.zeros(pos_auv.shape[0])
    coefficient = np.zeros(pos_auv.shape[0])

    for index in range(pos_auv.shape[0]):
        distance[index] = np.linalg.norm(pos_usv - pos_auv[index])
        horizontal_distance[index] = np.linalg.norm(pos_auv[index][:2])
        coefficient[index] = (
            horizontal_distance[index] ** 4
            - 2
            * distance[index] ** 2
            * horizontal_distance[index] ** 2
        ) / (2 * distance[index] ** 6)

    determinant_1 = np.sum(distance ** (-2))
    determinant_2 = np.sum(2 * coefficient + distance ** (-2))
    determinant_3 = 0

    for first_index in range(pos_auv.shape[0]):
        for second_index in range(
            first_index + 1,
            pos_auv.shape[0],
        ):
            first_vector = (
                pos_auv[first_index][:2] - pos_usv[:2]
            )
            second_vector = (
                pos_auv[second_index][:2] - pos_usv[:2]
            )
            first_norm = np.linalg.norm(first_vector)
            second_norm = np.linalg.norm(second_vector)
            denominator = first_norm * second_norm
            if denominator == 0:
                continue

            cross_z = (
                first_vector[0] * second_vector[1]
                - first_vector[1] * second_vector[0]
            )
            sine_angle = abs(cross_z) / denominator
            determinant_3 += (
                4
                * coefficient[first_index]
                * coefficient[second_index]
                * sine_angle**2
            )

    determinants = np.array(
        [determinant_1, determinant_2, determinant_3]
    )
    if np.sum(np.isnan(determinants)) != 0:
        return 0
    return -(determinant_1 * determinant_2 + determinant_3)


def calcposit_USV(bounds, tol, pos_auv):
    """Find a horizontal USV position for the supplied AUV geometry."""
    from scipy.optimize import differential_evolution

    def objective(pos_usv):
        return calcnegdetJ_USV(pos_usv, pos_auv)

    return differential_evolution(
        objective,
        bounds=bounds,
        tol=tol,
        maxiter=500,
    ).x


class USBL:
    """Simulate a cross-shaped USBL hydrophone array."""

    def __init__(self, seed=0) -> None:
        """Initialize acoustic and hydrophone-array parameters."""
        self.f = np.array([1.2e4, 1.4e4, 1.6e4, 1.8e4])
        self.c = 1500
        self.lamda = self.c / np.max(self.f)
        self.d = 0.4 * self.lamda
        self.f0 = 2.016e6
        self.hyd_posit = np.array(
            [
                [self.d / 2, 0, 0],
                [-self.d / 2, 0, 0],
                [0, self.d / 2, 0],
                [0, -self.d / 2, 0],
            ]
        )
        self.seed = _validate_seed(seed)
        self.reset()

    def reset(self, seed=None):
        """Reset the local acoustic-noise generator."""
        if seed is not None:
            self.seed = _validate_seed(seed)
        self._rng = np.random.default_rng(self.seed)

    def calcSNR(
        self,
        f,
        b,
        d,
        signal_format='active',
        **kwargs,
    ):
        """Calculate signal-to-noise ratio for active or passive sonar."""
        if 'format' in kwargs:
            signal_format = kwargs.pop('format')
        if kwargs:
            unexpected = ', '.join(sorted(kwargs))
            raise TypeError(
                f'Unexpected keyword argument(s): {unexpected}'
            )

        source_level = 145
        turbulence_noise = 17 - 30 * np.log10(f)
        shipping_noise = (
            40 + 26 * np.log10(f) - 60 * np.log10(f + 0.03)
        )
        wave_noise = (
            50 + 20 * np.log10(f) - 40 * np.log10(f + 0.4)
        )
        thermal_noise = -15 + 20 * np.log10(f)
        noise_level = 10 * np.log10(
            1000
            * b
            * (
                10 ** (turbulence_noise / 10)
                + 10 ** (shipping_noise / 10)
                + 10 ** (wave_noise / 10)
                + 10 ** (thermal_noise / 10)
            )
        )
        absorption = (
            0.11 * f**2 / (1 + f**2)
            + 44 * f**2 / (4100 + f**2)
            + 2.75e-4 * f**2
            + 0.003
        )
        transmission_loss = (
            15 * np.log10(d) + absorption * (0.001 * d)
        )
        target_strength = 3

        if signal_format == 'active':
            snr = (
                source_level
                - 2 * transmission_loss
                - noise_level
                + target_strength
            )
        elif signal_format == 'passive':
            snr = (
                source_level
                - transmission_loss
                + target_strength
            )
        else:
            raise NotImplementedError
        return snr

    def get_phasedelay(self, dist, idx=0):
        """Estimate noisy phase delay for the selected acoustic frequency."""
        time_length = int(10 * (self.f0 / self.f[idx]))
        time = np.arange(time_length) / self.f0
        real_delay = dist / self.c
        received_signal = np.sin(
            2 * np.pi * self.f[idx] * (time - real_delay)
        )
        snr = self.calcSNR(
            self.f[idx] / 1000,
            1,
            dist,
            signal_format='active',
        )
        noise = 10 ** (-snr / 10) * self._rng.standard_normal(
            time_length
        )
        received_signal += noise
        design_matrix = np.column_stack(
            (
                np.sin(2 * np.pi * self.f[idx] * time),
                np.cos(2 * np.pi * self.f[idx] * time),
            )
        )
        coefficients, _, _, _ = np.linalg.lstsq(
            design_matrix,
            received_signal,
            rcond=None,
        )
        sine_coefficient, cosine_coefficient = coefficients
        phase_diff = np.arctan2(
            cosine_coefficient,
            sine_coefficient,
        )
        return np.mod(phase_diff + np.pi, 2 * np.pi) - np.pi

    def time_estimate(self, signal, pulse):
        """Estimate pulse delay by discrete cross-correlation."""
        signal_length = len(signal)
        pulse_length = len(pulse)
        correlation = np.zeros(signal_length - pulse_length + 1)
        for start_index in range(
            signal_length - pulse_length + 1
        ):
            signal_data = signal[
                start_index:start_index + pulse_length
            ]
            correlation[start_index] = np.dot(signal_data, pulse)

        estimated_index = np.argmax(correlation)
        return estimated_index / self.f0

    def calc_timeDelay(self, real_t, f_idx=0):
        """Estimate round-trip time delay using noisy correlation."""
        cycle_count = 3
        original_time = np.linspace(
            0,
            cycle_count * 2 * np.pi,
            int(cycle_count * self.f0 / self.f[f_idx]),
            dtype=np.float64,
        )
        original_signal = np.sin(original_time)
        duration = 2 * cycle_count / self.f[f_idx]
        if real_t >= 1.0:
            raise NotImplementedError

        received_1 = np.zeros(int(self.f0 * duration))
        received_2 = np.zeros(int(self.f0 * duration))
        real_time_index = real_t * self.f0
        integer_time_index = int(real_time_index)
        real_time_index -= integer_time_index - 10
        pulse_length = int(
            cycle_count * self.f0 / self.f[f_idx]
        )
        received_1[
            int(real_time_index):int(real_time_index) + pulse_length
        ] = original_signal
        received_2[
            int(real_time_index) + 1:
            int(real_time_index) + pulse_length + 1
        ] = original_signal
        second_weight = real_time_index - int(real_time_index)
        received_signal = (
            second_weight * received_2
            + (1 - second_weight) * received_1
        )

        snr = self.calcSNR(
            self.f[f_idx] / 1000,
            1,
            real_t * self.c / 2,
            signal_format='active',
        )
        noise_scale = 10 ** (-snr / 10)
        received_signal += self._rng.normal(
            0,
            noise_scale,
            size=received_2.shape,
        )
        coarse_delay = (integer_time_index - 10) / self.f0
        return (
            self.time_estimate(received_signal, original_signal)
            + coarse_delay
        )

    def calcPosit(self, real_posit, idx=0):
        """Estimate a three-dimensional acoustic target position."""
        real_posit = np.asarray(real_posit, dtype=float)
        if real_posit.shape != (3,):
            raise ValueError('real_posit must have shape (3,)')
        if not np.all(np.isfinite(real_posit)):
            raise ValueError('real_posit must contain finite values')
        if np.linalg.norm(real_posit) <= 0.0:
            raise ValueError('real_posit must have non-zero range')
        calculated_position = np.zeros(3)
        real_hydrophone_positions = real_posit + self.hyd_posit
        real_delays = (
            np.linalg.norm(real_hydrophone_positions, axis=1)
            / self.c
            * 2
        )
        calculated_phases = np.array(
            [
                self.get_phasedelay(
                    real_delays[index] * self.c / 2,
                    idx,
                )
                for index in range(4)
            ]
        )

        if abs(calculated_phases[0] - calculated_phases[1]) > np.pi:
            calculated_phases[0] -= (
                np.sign(
                    calculated_phases[0] - calculated_phases[1]
                )
                * 2
                * np.pi
            )
        if abs(calculated_phases[3] - calculated_phases[2]) > np.pi:
            calculated_phases[3] -= (
                np.sign(
                    calculated_phases[3] - calculated_phases[2]
                )
                * 2
                * np.pi
            )

        phase_x = calculated_phases[1] - calculated_phases[0]
        phase_y = calculated_phases[3] - calculated_phases[2]
        calculated_delay = self.calc_timeDelay(
            real_delays[0],
            f_idx=idx,
        ) / 2
        range_estimate = self.c * calculated_delay
        position_scale = (
            self.c / (2 * np.pi * self.f[idx] * self.d)
        )
        calculated_position[0] = (
            position_scale * phase_x * range_estimate
        )
        calculated_position[1] = (
            position_scale * phase_y * range_estimate
        )
        depth_squared = max(
            0.0,
            range_estimate**2
            - calculated_position[0] ** 2
            - calculated_position[1] ** 2,
        )
        depth_sign = -1.0 if real_posit[2] < 0.0 else 1.0
        calculated_position[2] = depth_sign * np.sqrt(depth_squared)
        return calculated_position


def _validate_seed(seed):
    if not isinstance(seed, int) or seed < 0:
        raise ValueError('seed must be a non-negative integer')
    return seed
