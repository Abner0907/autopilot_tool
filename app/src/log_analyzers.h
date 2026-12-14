#pragma once

#include "log_analysis.h"

// The individual section analyzers. Each one fills in its section's
// metrics, findings and analysis-matrix rows; see log_analysis.h for the
// framework they plug into.
namespace loganalysis
{
using AnalyzerFn = void (*)(Context&, Section&);

void analyzeFlightMetadata(Context& ctx, Section& section);
void analyzeVehicleInformation(Context& ctx, Section& section);
void analyzeFirmwareInformation(Context& ctx, Section& section);
void analyzeLogIntegrity(Context& ctx, Section& section);
void analyzeFlightPhase(Context& ctx, Section& section);
void analyzeTrackingReview(Context& ctx, Section& section);
void analyzeRpmReview(Context& ctx, Section& section);
void analyzeEnergyReview(Context& ctx, Section& section);
void analyzeReturn(Context& ctx, Section& section);
void analyzeFlightMode(Context& ctx, Section& section);
void analyzeMission(Context& ctx, Section& section);
void analyzeGps(Context& ctx, Section& section);
void analyzePosition(Context& ctx, Section& section);
void analyzeVelocity(Context& ctx, Section& section);
void analyzeAttitude(Context& ctx, Section& section);
void analyzeAngularRate(Context& ctx, Section& section);
void analyzeImu(Context& ctx, Section& section);
void analyzeVibration(Context& ctx, Section& section);
void analyzeCompass(Context& ctx, Section& section);
void analyzeBarometer(Context& ctx, Section& section);
void analyzeAirspeed(Context& ctx, Section& section);
void analyzeRangefinder(Context& ctx, Section& section);
void analyzeOpticalFlow(Context& ctx, Section& section);
void analyzeEkf(Context& ctx, Section& section);
void analyzeAttitudeControl(Context& ctx, Section& section);
void analyzeRateControl(Context& ctx, Section& section);
void analyzePositionControl(Context& ctx, Section& section);
void analyzeVelocityControl(Context& ctx, Section& section);
void analyzeMotor(Context& ctx, Section& section);
void analyzeEsc(Context& ctx, Section& section);
void analyzeBattery(Context& ctx, Section& section);
void analyzePowerSystem(Context& ctx, Section& section);
void analyzeRc(Context& ctx, Section& section);
void analyzeTelemetry(Context& ctx, Section& section);
void analyzeCpu(Context& ctx, Section& section);
void analyzeMemory(Context& ctx, Section& section);
void analyzeScheduler(Context& ctx, Section& section);
void analyzeSystemStatus(Context& ctx, Section& section);
void analyzeEvents(Context& ctx, Section& section);
void analyzeFailsafe(Context& ctx, Section& section);
void analyzeParameters(Context& ctx, Section& section);
void analyzeMissionExecution(Context& ctx, Section& section);
void analyzeEnvironment(Context& ctx, Section& section);
void analyzeGpsTrack(Context& ctx, Section& section);
}  // namespace loganalysis
