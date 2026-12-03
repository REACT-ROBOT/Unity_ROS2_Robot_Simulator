using System;
using UnityEngine;

namespace Unity.Robotics.Core
{
    public static class Clock
    {
        // Since UnityScaled is the default Unity Time mode, we'll use that for this project
        // None of the other time modes are fully validated and guaranteed to be without issues
        public enum ClockMode
        {
            // Time delta scaled by simulation speed to the start of the current frame, since the beginning of the game
            UnityScaled,
            // Real time delta to the exact moment this function is called, since beginning of the game 
            // UnityUnscaled,
            // Real time delta since the Unix Epoch (1/1/1970 @ midnight)
            // UnixEpoch,
            // Examples of other potentially useful clock modes...
            // UnixEpochUtc,
            // DateTimeNow,
            // DateTimeNowUtc,
            // ExternalClock
        }

        public const double k_NanoSecondsInSeconds = 1e9;

        static readonly DateTime k_UnixEpoch = new DateTime(1970, 1, 1, 0, 0, 0, 0);
        // Time the application started, relative to Unix Epoch
        static readonly double k_StartTimeEpochSeconds = SecondsSinceUnixEpoch - Time.realtimeSinceStartupAsDouble;
        
        static double SecondsSinceUnixEpoch => (DateTime.Now - k_UnixEpoch).TotalSeconds;
        static double UnityUnscaledTimeSinceFrameStart =>
            Time.realtimeSinceStartupAsDouble - Time.unscaledTimeAsDouble;

        // Origin of the published simulation clock. Time.timeAsDouble cannot be
        // rewound, so ResetTime() moves this origin forward instead; every
        // reader below subtracts it. Needed by ResetSimulation's SCOPE_TIME,
        // which is specified to put the simulated clock back to the start.
        static double s_TimeOrigin;

        /// <summary>
        /// Put the published simulation clock back to zero.
        /// </summary>
        public static void ResetTime()
        {
            s_TimeOrigin = Time.timeAsDouble;
        }

        /// <summary>Seconds of simulated time since the last ResetTime().</summary>
        public static double TimeOrigin => s_TimeOrigin;

        /// <summary>
        /// True while every frame advances the clock by exactly one physics step
        /// (SimulationPacer). Now then is the step's own time, without the real time
        /// elapsed inside the frame: with Time.captureDeltaTime set, real time and
        /// the frame's time no longer run together, and everything produced by one
        /// step should carry one stamp.
        /// </summary>
        public static bool FrameLocked;

        /// <summary>
        /// Simulated time of the physics step: inside FixedUpdate, and after it
        /// (WaitForFixedUpdate), the time of the step that is running or has just
        /// run. The state read right after a step is the one a frame at this time
        /// shows, so this is the stamp for data sampled per physics step -- unlike
        /// Now it advances by exactly fixedDeltaTime from one step to the next.
        /// </summary>
        public static double PhysicsTime => Time.fixedTimeAsDouble - s_TimeOrigin + StepTimeOffset;

        /// <summary>
        /// Frame time minus the time of the physics step run in that frame, while
        /// FrameLocked (0 otherwise). Unity runs a step once the frame's time has
        /// reached the step's time plus one step, so with one step per frame the
        /// two differ by a constant of about one step. Sensors read in Update stamp
        /// the frame's time; adding this puts the per-step data (joint_states,
        /// /clock) of the same frame on the same time.
        /// </summary>
        public static double StepTimeOffset;

        public static double TimeSinceFrameStart => Now - FrameStartTimeInSeconds;

        public static double FrameStartTimeInSeconds
        {
            get
            {
                return Mode switch
                {
                    // This might be an approximation... needs testing.
                    ClockMode.UnityScaled => Time.timeAsDouble - s_TimeOrigin,
                    // ClockMode.UnityUnscaled => Time.unscaledTimeAsDouble,
                    // ClockMode.UnixEpoch => k_StartTimeEpochSeconds + UnityUnscaledTimeSinceFrameStart,
                    _ => throw new NotImplementedException()
                };
            }
        }

        public static double NowTimeInSeconds
        {
            get
            {
                return Mode switch
                {
                    ClockMode.UnityScaled => FrameLocked
                        ? (Time.inFixedTimeStep ? PhysicsTime : Time.timeAsDouble - s_TimeOrigin)
                        : Time.timeAsDouble - s_TimeOrigin + UnityUnscaledTimeSinceFrameStart * Time.timeScale,
                    // ClockMode.UnityUnscaled => Time.realtimeSinceStartupAsDouble,
                    // ClockMode.UnixEpoch => SecondsSinceUnixEpoch,
                    _ => throw new NotImplementedException()
                };
            }
        }
        
        // NOTE: Precision loss vs. other time measurements due to no deltaTimeAsDouble interface
        public static float DeltaTimeInSeconds
        {
            get
            {
                return Mode switch
                {
                    ClockMode.UnityScaled => Time.deltaTime,
                    _ => Time.unscaledDeltaTime,
                };
            }
        }

        public static ClockMode Mode = ClockMode.UnityScaled;

        // Simple interfaces for supporting commonly used vocabulary
        public static double Now => NowTimeInSeconds;
        public static double time => FrameStartTimeInSeconds;
        public static float deltaTime => DeltaTimeInSeconds;

        // WARNING: These functions could potentially mess up threaded access to this clock class.
        //          Would need to include some mutex locking to keep these calls thread-safe
        public static double GetFrameTime(ClockMode temporaryMode)
        {
            var originalMode = Mode;
            Mode = temporaryMode;
            var t = FrameStartTimeInSeconds;
            Mode = originalMode;
            return t;
        }

        public static double GetNowTime(ClockMode temporaryMode)
        {
            var originalMode = Mode;
            Mode = temporaryMode;
            var t = NowTimeInSeconds;
            Mode = originalMode;
            return t;
        }
    }
}
