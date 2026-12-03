using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Rosgraph;

using Unity.Robotics.Core;

/// <summary>
/// シミュレーション時刻を /clock (rosgraph_msgs/Clock) へ publish する。
/// use_sim_time で動く ROS 2 ノードはこのトピックを時計にする。
/// </summary>
/// <remarks>
/// /clock はロボット単位ではなくシミュレータ全体で 1 本のグローバルトピック。
/// 起動時に SimulationControl が 1 つだけ取り付け、名前空間も付けず、
/// デスポーンや reset_simulation でも登録を解除しない。時刻は publish のたびに
/// Clock.Now を読むので、SCOPE_TIME でのリセットは次の publish から自動で反映される。
/// </remarks>
public class ClockPub : MonoBehaviour
{
    public string topicName = "/clock";

    [Header("publish レート [Hz] (実時間基準)")]
    public float publishRate = 100.0f;

    private ROSConnection ros;
    private float _elapsed;
    private double _lastReal;

    // Pre-allocated message to avoid GC allocations
    private ClockMsg _clockMsg;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        // 二重登録を避ける (理由は JointStatePub.Start のコメントを参照)。
        RosTopicState topicState = ros.GetTopic(topicName);
        if (topicState == null || !topicState.IsPublisher)
        {
            ros.RegisterPublisher<ClockMsg>(topicName, 15);
        }

        _clockMsg = new ClockMsg();
    }

    // FixedUpdate は Time.timeScale = 0 (停止・一時停止) の間は回らないので、
    // Update から実時間 (unscaledDeltaTime) の周期で publish する。Gazebo と同じく
    // 一時停止中も凍結した値を流し続けることで、use_sim_time なノードが
    // 時計を失って止まるのを防ぐ。
    // 1 フレーム 1 物理ステップで刻んでいる間 (SimulationPacer) は、時刻はステップごとに
    // しか変わらない。ステップの先頭 (物理演算と joint_states より前) で出す: 後から
    // Update で出すと、同じステップの joint_states が「まだ来ていない時刻」のスタンプで
    // 先に届く。ステップの周期が publish 周期より短いときは Update 側で間引いて出す。
    void FixedUpdate()
    {
        if (publishRate <= 0.0f || !PublishesEveryStep) return;
        PublishNow();
        _publishedInFixedUpdate = true;
    }

    private bool PublishesEveryStep =>
        Clock.FrameLocked && Time.timeScale > 0f
        && Time.fixedDeltaTime / Time.timeScale >= (1.0f / publishRate) * 0.999f;

    private bool _publishedInFixedUpdate;

    private void PublishNow()
    {
        var timestamp = new TimeStamp(Clock.Now);
        _clockMsg.clock.sec = timestamp.Seconds;
        _clockMsg.clock.nanosec = timestamp.NanoSeconds;
        ros.Publish(topicName, _clockMsg);
    }

    void Update()
    {
        if (publishRate <= 0.0f) return;
        float interval = 1.0f / publishRate;

        // 実時間は realtimeSinceStartup の差で測る (captureDeltaTime が効いている間は
        // unscaledDeltaTime が実時間でなくなる)。
        double nowReal = Time.realtimeSinceStartupAsDouble;
        float realDelta = _lastReal > 0.0 ? (float)(nowReal - _lastReal) : 0f;
        _lastReal = nowReal;

        if (_publishedInFixedUpdate)
        {
            // このフレームのぶんは FixedUpdate で出した。
            _publishedInFixedUpdate = false;
            _elapsed = 0f;
            return;
        }
        _elapsed += realDelta;
        if (_elapsed < interval) return;
        _elapsed -= interval;
        // フレーム落ちで大きく遅れても次のフレームで連射しない。周期は 1 個分だけ繰り越す。
        if (_elapsed > interval) _elapsed = interval;

        // Clock.Now は timeScale が 0 の間は進まないため、一時停止中は
        // 最後の値のまま publish され続ける。
        PublishNow();
    }
}
