using System;
using System.Threading;
using UnityEngine;
using UnityEngine.Rendering;
using Unity.Robotics.Core;

/// <summary>
/// 再生中、1 フレームにちょうど 1 回だけ物理ステップを進め、そのステップを実時間の
/// 一定周期 (fixedDeltaTime / timeScale) で始める。既定で有効 (settings.step_pacing、
/// 環境変数 SIM_STEP_PACING、サイドバーの "Step Pacing": catch_up / slow_down / off)。
/// off にするとフレームと物理が別々のレートで回る以前の挙動になる。
/// </summary>
/// <remarks>
/// Unity は物理ステップをフレームの先頭でしか回さないので、フレームレートと物理
/// レートが別々だと (60 FPS と 50 Hz)、ステップは 16.7 ms 刻みが 4 回と 33.3 ms が
/// 1 回の並びになり、joint_states もセンサも指令の反映もその並びで出る。
///
/// ここではフレームの側を物理に合わせる:
/// - Time.captureDeltaTime で 1 フレームに進む時刻を物理の 1 刻みに固定する
///   (step_simulation と同じ仕組み)。フレームが重くても軽くても 1 フレーム 1 ステップ。
/// - Unity のフレームレート制限は外し (targetFrameRate = -1)、FixedUpdate の先頭
///   (受信した指令の配布より前) で次の刻みの時刻まで自分で待つ。待っている間に
///   届いた指令は、その直後の配布でこのステップに入る。
/// - 描画は OnDemandRendering で target_fps 相当に間引く。物理レートを上げても
///   描画の負荷は増えない。
/// - 時刻 (Clock.Now) はフレーム内の経過を足さず、ステップの時刻そのものにする。
///
/// フレームが周期に間に合わないとき (描画やカメラが重い場面) の扱いは選べる (同じ設定の値):
/// - "catch_up" (既定): 実時間を守る。遅れたぶん、次のフレームで物理を複数ステップ回す。
///   描画とカメラのレートが物理より下がり、同じフレームのステップは間を空けずに続く
///   (この仕組みを使わないときと同じ並び)。RTF は 1 のまま。
/// - "slow_down": 1 フレーム 1 ステップを守る。間に合わないぶんシミュレーション時刻が
///   実時間より遅れる (RTF が下がる)。フレームとステップの対応を崩したくない用途向け。
/// 遅れが上限 (slow_down は MaxCatchUp、catch_up は MaxCatchUpSteps) を超えたぶんは捨てる
/// (catch_up でそうなるのは、フレームが 3 FPS を割るか、物理そのものが間に合わない場合)。
/// </remarks>
[DefaultExecutionOrder(-20000)]  // ROSConnection (-10000) の受信配布より前
public class SimulationPacer : MonoBehaviour
{
    public const string EnvVar = "SIM_STEP_PACING";
    public const string StatsEnvVar = "SIM_PACING_STATS";

    /// <summary>有効にするか (settings / 環境変数。実行中に切り替えてよい)。</summary>
    public static bool Enabled = true;
    /// <summary>追いつきを許す遅れの上限 [s] (実時間)。</summary>
    public static double MaxCatchUp = 0.1;
    /// <summary>catch_up のときの上限 [s]。Unity の maximumDeltaTime の既定と同じ。</summary>
    public static double MaxCatchUpSteps = 1.0 / 3.0;
    static double BacklogLimit => CatchUpWhenLate ? Math.Max(MaxCatchUp, MaxCatchUpSteps) : MaxCatchUp;
    /// <summary>
    /// フレームが周期に間に合わないとき、次のフレームで物理を複数ステップ回して実時間に
    /// 追いつくか (true、既定)。false なら 1 フレーム 1 ステップを守り、RTF が下がる。
    /// </summary>
    public static bool CatchUpWhenLate = true;

    /// <summary>いまの設定: "catch_up" / "slow_down" / "off"。</summary>
    public static string Mode => !Enabled ? "off" : CatchUpWhenLate ? "catch_up" : "slow_down";

    /// <summary>"catch_up" / "slow_down" / "off" を設定する (実行中でもよい)。知らない値は false を返す。</summary>
    public static bool TrySetMode(string value)
    {
        switch ((value ?? "").Trim().ToLowerInvariant())
        {
            case "catch_up": case "1": Enabled = true; CatchUpWhenLate = true; return true;
            case "slow_down": Enabled = true; CatchUpWhenLate = false; return true;
            case "off": case "0": Enabled = false; return true;
            default: return false;
        }
    }

    /// <summary>いまこの仕組みでフレームを刻んでいるか。</summary>
    public static bool Active { get; private set; }

    // Thread.Sleep の誤差を見込んで、最後のこの時間はスピンで待つ。
    const double k_SpinMargin = 0.0015;

    int m_RenderFps = 60;
    int m_TargetFpsBefore = -1;
    double m_NextStep = -1.0;
    int m_StepsThisFrame;
    double m_LastFixedTime;
    double m_LastStepLateness;  // このフレーム最後のステップが、予定より遅れて始まった時間 [s]
    double m_MinOffset = double.MaxValue, m_MaxOffset = double.MinValue;

    // 統計 (SIM_PACING_STATS=1 のとき 10 秒ごとにログへ)。
    bool m_Stats;
    double m_StatsStart;
    long m_Frames, m_Steps, m_FramesNotOneStep, m_FramesCatchUp, m_Late, m_Dropped;
    double m_MaxWakeError, m_SumWakeError;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap()
    {
        if (FindFirstObjectByType<SimulationPacer>(FindObjectsInactive.Include) != null)
        {
            return;
        }
        var go = new GameObject("SimulationPacer");
        DontDestroyOnLoad(go);
        go.AddComponent<SimulationPacer>();
    }

    void Awake()
    {
        string env = Environment.GetEnvironmentVariable(EnvVar);
        if (!string.IsNullOrEmpty(env))
        {
            if (TrySetMode(env))
            {
                Debug.Log($"[SimulationPacer] {EnvVar} = {env} -> {Mode}");
            }
            else
            {
                Debug.LogWarning($"[SimulationPacer] {EnvVar} = '{env}' is not catch_up, slow_down or off; ignored (using {Mode})");
            }
        }
        string stats = Environment.GetEnvironmentVariable(StatsEnvVar);
        m_Stats = !string.IsNullOrEmpty(stats) && stats != "0";
    }

    void Update()
    {
        bool want = Enabled && Time.timeScale > 0f && !SimulationControl.SteppingActive;
        if (want && !Active) Enter();
        else if (!want && Active) Leave();

        if (!Active)
        {
            return;
        }

        // このフレームの時刻と、このフレームで回ったステップの時刻の差 (Clock.StepTimeOffset)。
        // フレームの時刻はステップの整数倍ずつ進むので、何ステップ回ったフレームでも同じ値になる。
        if (m_StepsThisFrame >= 1)
        {
            double offset = Time.timeAsDouble - m_LastFixedTime;
            Clock.StepTimeOffset = offset;
            if (offset < m_MinOffset) m_MinOffset = offset;
            if (offset > m_MaxOffset) m_MaxOffset = offset;
        }

        // 次のフレームで進む時刻 = 物理の 1 刻み。timeScale は captureDeltaTime にも
        // 掛かるので割っておく (実時間の周期は fixedDeltaTime / timeScale)。
        // このフレームの最後のステップが 1 周期以上遅れて始まっていたら、次のフレームは
        // そのぶん多く回す (catch_up)。フレーム内の 2 回目以降も FixedUpdate で予定の時刻まで
        // 待つので、回しすぎて実時間を追い越すことはない。
        double period = Time.fixedDeltaTime / (double)Time.timeScale;
        int stepsNext = 1;
        if (CatchUpWhenLate && m_StepsThisFrame >= 1 && m_LastStepLateness >= period)
        {
            int maxSteps = Math.Max(1, (int)(BacklogLimit / period));
            stepsNext = Math.Min(1 + (int)(m_LastStepLateness / period), maxSteps);
        }
        float capture = stepsNext * Time.fixedDeltaTime / Time.timeScale;
        if (Time.maximumDeltaTime < stepsNext * Time.fixedDeltaTime)
        {
            Time.maximumDeltaTime = stepsNext * Time.fixedDeltaTime;
        }
        if (Time.captureDeltaTime != capture)
        {
            Time.captureDeltaTime = capture;
        }

        // GUI や settings が targetFrameRate を書いたら、それを描画レートとして受け取る。
        if (Application.targetFrameRate > 0)
        {
            m_RenderFps = Application.targetFrameRate;
            m_TargetFpsBefore = m_RenderFps;
            Application.targetFrameRate = -1;
        }
        double stepRate = Time.timeScale / (double)Time.fixedDeltaTime;
        int interval = Mathf.Max(1, (int)Math.Round(stepRate / Mathf.Max(1, m_RenderFps)));
        if (OnDemandRendering.renderFrameInterval != interval)
        {
            OnDemandRendering.renderFrameInterval = interval;
        }

        if (m_Stats)
        {
            m_Frames++;
            if (m_StepsThisFrame != 1) m_FramesNotOneStep++;
            if (m_StepsThisFrame > 1) m_FramesCatchUp++;
            double now = Time.realtimeSinceStartupAsDouble;
            if (now - m_StatsStart >= 10.0)
            {
                double span = now - m_StatsStart;
                Debug.Log($"[SimulationPacer] {span:F1} s: frames {m_Frames}, steps {m_Steps} " +
                          $"({m_Steps / span:F2} /s, want {stepRate:F2}), frames with != 1 step {m_FramesNotOneStep} (of them catching up {m_FramesCatchUp}), " +
                          $"late starts {m_Late}, backlog dropped {m_Dropped}, " +
                          $"wake error mean {(m_Steps > 0 ? m_SumWakeError / m_Steps * 1e3 : 0):F3} ms max {m_MaxWakeError * 1e3:F3} ms, " +
                          $"render every {interval}, frame - step time {m_MinOffset * 1e3:F4}..{m_MaxOffset * 1e3:F4} ms");
                m_MinOffset = double.MaxValue; m_MaxOffset = double.MinValue;
                m_StatsStart = now;
                m_Frames = m_Steps = m_FramesNotOneStep = m_FramesCatchUp = m_Late = m_Dropped = 0;
                m_MaxWakeError = m_SumWakeError = 0;
            }
        }
        m_StepsThisFrame = 0;
    }

    void FixedUpdate()
    {
        if (!Active)
        {
            return;
        }
        m_StepsThisFrame++;
        m_LastFixedTime = Time.fixedTimeAsDouble;

        double period = Time.fixedDeltaTime / (double)Time.timeScale;
        double now = Time.realtimeSinceStartupAsDouble;
        if (m_NextStep < 0.0)
        {
            m_NextStep = now;
        }
        else if (now - m_NextStep > BacklogLimit)
        {
            // 追いつけない遅れは捨てる: ここから刻み直す。
            m_NextStep = now;
            m_Dropped++;
        }
        else if (now < m_NextStep)
        {
            double remaining = m_NextStep - now;
            if (remaining > k_SpinMargin)
            {
                Thread.Sleep((int)((remaining - k_SpinMargin) * 1000.0));
            }
            while (Time.realtimeSinceStartupAsDouble < m_NextStep)
            {
                Thread.SpinWait(20);
            }
        }
        else
        {
            m_Late++;
        }

        m_LastStepLateness = Time.realtimeSinceStartupAsDouble - m_NextStep;
        if (m_Stats)
        {
            double err = m_LastStepLateness;
            m_Steps++;
            m_SumWakeError += err;
            if (err > m_MaxWakeError) m_MaxWakeError = err;
        }
        m_NextStep += period;
    }

    void Enter()
    {
        Active = true;
        Clock.FrameLocked = true;
        m_NextStep = -1.0;
        m_LastStepLateness = 0.0;
        m_TargetFpsBefore = Application.targetFrameRate;
        if (m_TargetFpsBefore > 0)
        {
            m_RenderFps = m_TargetFpsBefore;
        }
        Application.targetFrameRate = -1;
        m_StatsStart = Time.realtimeSinceStartupAsDouble;
        Debug.Log($"[SimulationPacer] on: one physics step per frame, every " +
                  $"{Time.fixedDeltaTime / Time.timeScale * 1e3:F3} ms of real time; rendering at about {m_RenderFps} FPS; " +
                  $"when a frame is late: {(CatchUpWhenLate ? "catch_up (several steps in the next frame, real time kept)" : "slow_down (one step per frame kept, simulation time falls behind)")}");
    }

    void Leave()
    {
        Active = false;
        Clock.FrameLocked = false;
        Clock.StepTimeOffset = 0.0;
        // step_simulation は captureDeltaTime を自分で決めるので、そこへは手を出さない。
        if (!SimulationControl.SteppingActive)
        {
            Time.captureDeltaTime = 0f;
        }
        Application.targetFrameRate = m_TargetFpsBefore;
        OnDemandRendering.renderFrameInterval = 1;
    }

    void LateUpdate()
    {
        // step_simulation が終わりに「始まる前の captureDeltaTime」へ戻すので、再生中に
        // ステップへ入った場合はこちらの値が残る。止まっている間は 0 に戻しておく。
        if (Enabled && !Active && !SimulationControl.SteppingActive
            && Time.timeScale == 0f && Time.captureDeltaTime != 0f)
        {
            Time.captureDeltaTime = 0f;
        }
    }

    void OnDisable()
    {
        if (Active)
        {
            Leave();
        }
    }
}
