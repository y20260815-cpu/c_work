#pragma once

namespace BemfMonitoring {
constexpr float magnitude(float value) {
	return value < 0.0f ? -value : value;
}

constexpr bool useFilteredSample(bool driveOff, float targetPwm,
		float previousRpm, float minRpm) {
	return !driveOff && magnitude(targetPwm) <= 0.05f
			&& magnitude(previousRpm) >= minRpm;
}

constexpr bool canTrackOffset(bool driveOff, float sample, float offset,
		float filteredRpm, float bemfToRpm, float minRpm) {
	return driveOff && magnitude(filteredRpm) < minRpm
			&& magnitude(sample - offset) * bemfToRpm < minRpm;
}
}
