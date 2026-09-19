using System;
using System.Collections;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using Unity.Robotics.Core;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;
using RosMessageTypes.SimulationInterfaces;
using RosMessageTypes.Std;

/// <summary>
/// 学習ループ向けの直結 TCP サーバ。ROS 2 を通さずに
/// 「複数エンティティへの関節指令 → N ステップ → 全エンティティの関節状態」を
/// 1 往復で行う。
/// </summary>
/// <remarks>
/// step_and_observe サービス (SimulationLearningServices.cs) と同じ意味の操作を、
/// ROS-TCP-Endpoint と DDS を経由せずに提供する。往復の固定費が数 ms〜10 ms から
/// 1 ms 未満になり、1 往復で何体でも束ねられる (ステップ中は 1 フレームに
/// 1 物理ステップなので、エンティティ数を増やしてもフレーム数は増えない)。
///
/// 有効化: settings.learning_port (simulation_resources.json) か環境変数
/// SIM_LEARNING_PORT。既定は無効で、既存の挙動には何も影響しない。
/// 指令の適用は JointStateSub.ApplyCommand、ステップは RunSteps、観測は
/// BuildObservation と、ROS 経路と同じ関数を使う。
///
/// プロトコル (リトルエンディアン、1 フレーム = uint32 長 + 本文):
///   要求: uint8 op (1=INFO, 2=RESET, 3=STEP, 4=PING, 5=PAUSE, 6=SPAWN, 7=PLAY)
///         STEP は steps=0 なら再生中 (PLAYING) でも受け付け、指令の適用と観測だけを行う (ライブ実行)
///         SPAWN: 文字列 name, 文字列 urdf_path, float64 x, y, z, yaw (ROS 座標系) → 応答は status + 文字列 entity_name
///         uint16 n, n × 文字列 (uint16 長 + UTF-8) = エンティティ名
///         STEP のみ: uint32 steps, n × { uint16 m, m × { 文字列 関節名, float32 pos, vel, eff } }
///                    (pos/vel/eff は NaN で「指定しない」)
///   応答: uint8 status (0=OK), status != 0 なら 文字列 error
///         OK なら uint16 n, n × { uint16 k, k × { 文字列 関節名, float64 pos, vel, eff },
///                                 float64 × 13 基体状態 (ROS 座標系・world: 位置 xyz、姿勢 xyzw、
///                                 線速度 xyz、角速度 xyz) },
///                 float64 sim_time (物理時間)
///   RESET は関節をゼロ姿勢に戻し、基体をスポーン時の姿勢に置き直す (reset_simulation の
///   SCOPE_STATE と同じ手順をエンティティ単位で行う)。
/// </remarks>
public partial class SimulationControl
{
    public const string LearningPortEnvVar = "SIM_LEARNING_PORT";

    private const byte k_OpInfo = 1;
    private const byte k_OpReset = 2;
    private const byte k_OpStep = 3;
    private const byte k_OpPing = 4;
    private const byte k_OpPause = 5;  // set_simulation_state(PAUSED) と同じ遷移
    private const byte k_OpSpawn = 6;  // spawn_entity と同じ経路 (URDF のパスを直接渡す)
    private const byte k_OpPlay = 7;   // set_simulation_state(PLAYING) と同じ遷移 (ライブ実行用)
    private const byte k_OpSetPose = 8; // エンティティの基体を (x, y, z, yaw) へ置き直す (以後の RESET もそこへ戻る)
    private const byte k_OpSetJoints = 9; // 関節を指定の位置へ直接置く (速度 0、駆動目標も同じ値)。エピソード開始姿勢のばらつき用
    private const byte k_OpSetDynamics = 10; // 質量・摩擦・駆動ゲインをスポーン時の値に対する倍率で変える (domain randomization)

    /// <summary>SET_DYNAMICS が倍率の基準にする、スポーン時の値。</summary>
    private class DynamicsOriginals
    {
        public List<(ArticulationBody body, float mass)> masses = new List<(ArticulationBody, float)>();
        public List<(ArticulationBody body, float stiffness, float damping)> drives = new List<(ArticulationBody, float, float)>();
        public List<(Collider collider, PhysicsMaterial material)> colliders = new List<(Collider, PhysicsMaterial)>();
    }
    private readonly Dictionary<string, DynamicsOriginals> m_DynamicsOriginals = new Dictionary<string, DynamicsOriginals>();
    private const int k_MaxFrameBytes = 64 * 1024 * 1024;

    private class LearningRequest
    {
        public byte[] payload;
        public byte[] response;
        public readonly ManualResetEventSlim done = new ManualResetEventSlim(false);
    }

    private TcpListener m_LearningListener;
    private Thread m_LearningThread;
    private volatile bool m_LearningStop;
    private readonly ConcurrentQueue<LearningRequest> m_LearningQueue = new ConcurrentQueue<LearningRequest>();

    private void StartLearningServerIfConfigured()
    {
        int port = 0;
        string fromEnv = Environment.GetEnvironmentVariable(LearningPortEnvVar);
        if (!string.IsNullOrEmpty(fromEnv))
        {
            int.TryParse(fromEnv, out port);
        }
        else if (SimulationResources.Settings != null)
        {
            port = SimulationResources.Settings.learning_port;
        }
        if (port <= 0)
        {
            return;
        }

        try
        {
            m_LearningListener = new TcpListener(IPAddress.Any, port);
            m_LearningListener.Start();
        }
        catch (Exception e)
        {
            Debug.LogError($"[LearningServer] could not listen on port {port}: {e.Message}");
            m_LearningListener = null;
            return;
        }
        m_LearningStop = false;
        m_LearningThread = new Thread(LearningAcceptLoop) { IsBackground = true, Name = "LearningServer" };
        m_LearningThread.Start();
        StartCoroutine(LearningMainLoop());
        Debug.Log($"[LearningServer] listening on port {port}");
    }

    private void OnApplicationQuit()
    {
        StopLearningServer();
    }

    private void StopLearningServer()
    {
        m_LearningStop = true;
        try { m_LearningListener?.Stop(); } catch (Exception) { }
        m_LearningListener = null;
        // 待っている要求は空応答で解放する (スレッドが送信で失敗しても閉じるだけ)。
        while (m_LearningQueue.TryDequeue(out LearningRequest req))
        {
            req.response = EncodeError("simulator shutting down");
            req.done.Set();
        }
    }

    // ------------------------------------------------------------- 通信スレッド
    private void LearningAcceptLoop()
    {
        while (!m_LearningStop)
        {
            TcpClient client;
            try
            {
                client = m_LearningListener.AcceptTcpClient();
            }
            catch (Exception)
            {
                break; // Stop() で抜ける
            }
            client.NoDelay = true;
            using (client)
            using (NetworkStream stream = client.GetStream())
            {
                try
                {
                    ServeLearningClient(stream);
                }
                catch (IOException) { }
                catch (ObjectDisposedException) { }
                catch (Exception e)
                {
                    Debug.LogWarning($"[LearningServer] client error: {e.Message}");
                }
            }
        }
    }

    private void ServeLearningClient(NetworkStream stream)
    {
        var lenBuf = new byte[4];
        while (!m_LearningStop)
        {
            ReadExactly(stream, lenBuf, 4);
            int len = BitConverter.ToInt32(lenBuf, 0);
            if (len <= 0 || len > k_MaxFrameBytes)
            {
                throw new IOException($"bad frame length {len}");
            }
            var req = new LearningRequest { payload = new byte[len] };
            ReadExactly(stream, req.payload, len);

            if (req.payload[0] == k_OpPing)
            {
                req.response = new byte[] { 0 };
            }
            else
            {
                m_LearningQueue.Enqueue(req);
                req.done.Wait();
            }
            byte[] outLen = BitConverter.GetBytes(req.response.Length);
            stream.Write(outLen, 0, 4);
            stream.Write(req.response, 0, req.response.Length);
            stream.Flush();
        }
    }

    private static void ReadExactly(NetworkStream stream, byte[] buf, int len)
    {
        int read = 0;
        while (read < len)
        {
            int n = stream.Read(buf, read, len - read);
            if (n <= 0)
            {
                throw new IOException("connection closed");
            }
            read += n;
        }
    }

    // --------------------------------------------------------------- メインスレッド
    private IEnumerator LearningMainLoop()
    {
        while (!m_LearningStop)
        {
            if (m_LearningQueue.TryDequeue(out LearningRequest req))
            {
                yield return HandleLearningRequest(req);
            }
            else
            {
                yield return null;
            }
        }
    }

    private IEnumerator HandleLearningRequest(LearningRequest req)
    {
        byte[] response = null;
        string error = null;
        List<string> names = null;
        List<JointStateMsg> commands = null;
        ulong steps = 0;
        byte op = req.payload[0];
        if (op == k_OpSpawn)
        {
            yield return HandleSpawnRequest(req);
            yield break;
        }
        if (op == k_OpSetPose)
        {
            HandleSetPoseRequest(req);
            yield break;
        }
        if (op == k_OpSetJoints)
        {
            HandleSetJointsRequest(req);
            yield break;
        }
        if (op == k_OpSetDynamics)
        {
            HandleSetDynamicsRequest(req);
            yield break;
        }
        try
        {
            using (var r = new BinaryReader(new MemoryStream(req.payload)))
            {
                r.ReadByte();
                int n = r.ReadUInt16();
                names = new List<string>(n);
                for (int i = 0; i < n; i++) names.Add(ReadString(r));
                if (op == k_OpStep)
                {
                    steps = r.ReadUInt32();
                    commands = new List<JointStateMsg>(n);
                    for (int i = 0; i < n; i++)
                    {
                        int m = r.ReadUInt16();
                        var msg = new JointStateMsg
                        {
                            header = new HeaderMsg { stamp = new TimeMsg() },
                            name = new string[m], position = new double[m],
                            velocity = new double[m], effort = new double[m]
                        };
                        // NaN は「指定しない」。JointStateSub は配列長で有無を見るので、
                        // 指定しない成分は空配列にしたいが、関節ごとに混在させられない。
                        // v0 では position/velocity/effort の各配列を「どれか 1 つでも
                        // 有効なら全体を送る」とし、無効成分は現在値を保つよう NaN を
                        // 0 ではなく「送らない」扱いにするため、成分ごとに全 NaN なら配列を空にする。
                        bool anyPos = false, anyVel = false, anyEff = false;
                        for (int j = 0; j < m; j++)
                        {
                            msg.name[j] = ReadString(r);
                            float pos = r.ReadSingle(), vel = r.ReadSingle(), eff = r.ReadSingle();
                            msg.position[j] = pos; msg.velocity[j] = vel; msg.effort[j] = eff;
                            anyPos |= !float.IsNaN(pos); anyVel |= !float.IsNaN(vel); anyEff |= !float.IsNaN(eff);
                        }
                        if (!anyPos) msg.position = new double[0];
                        if (!anyVel) msg.velocity = new double[0];
                        if (!anyEff) msg.effort = new double[0];
                        commands.Add(msg);
                    }
                }
            }
        }
        catch (Exception e)
        {
            error = $"malformed request: {e.Message}";
        }

        if (error == null && op != k_OpInfo && op != k_OpReset && op != k_OpStep && op != k_OpPause && op != k_OpPlay)
        {
            error = $"unknown op {op}";
        }
        if (error == null && !IsWorldLoaded)
        {
            error = "No world is loaded";
        }
        if (error == null && op == k_OpPlay)
        {
            // set_simulation_state(PLAYING) と同じ経路。ライブ実行 (実時間で方策を回す) の入口。
            if (m_SimulationState != SimulationStateMsg.STATE_PLAYING)
            {
                CancelStepping();
                try
                {
                    ApplySimulationState(SimulationStateMsg.STATE_PLAYING);
                }
                catch (Exception e)
                {
                    error = $"Failed to play: {e.Message}";
                }
            }
            if (error != null)
            {
                req.response = EncodeError(error);
            }
            else
            {
                using (var ms = new MemoryStream())
                using (var w = new BinaryWriter(ms))
                {
                    w.Write((byte)0); w.Write((ushort)0); w.Write(Time.fixedTimeAsDouble);
                    req.response = ms.ToArray();
                }
            }
            req.done.Set();
            yield break;
        }
        if (error == null && op == k_OpPause)
        {
            // set_simulation_state(PAUSED) と同じ経路。学習クライアントが ROS 2 を
            // 使わずに済むようにするための入口で、意味は同じ。
            if (m_SimulationState != SimulationStateMsg.STATE_PAUSED)
            {
                CancelStepping();
                try
                {
                    ApplySimulationState(SimulationStateMsg.STATE_PAUSED);
                }
                catch (Exception e)
                {
                    error = $"Failed to pause: {e.Message}";
                }
            }
            req.response = error != null ? EncodeError(error) : new byte[] { 0, 0, 0 };  // OK, 0 entities
            if (error == null)
            {
                // 空の観測 + sim_time の形にそろえる
                using (var ms = new MemoryStream())
                using (var w = new BinaryWriter(ms))
                {
                    w.Write((byte)0); w.Write((ushort)0); w.Write(Clock.Now);
                    req.response = ms.ToArray();
                }
            }
            req.done.Set();
            yield break;
        }
        bool observeOnly = op == k_OpStep && steps == 0;
        if (error == null && op != k_OpInfo && !observeOnly && m_SimulationState != SimulationStateMsg.STATE_PAUSED)
        {
            error = $"Simulation must be paused; it is in state {m_SimulationState}";
        }
        if (error == null && observeOnly && m_SimulationState == SimulationStateMsg.STATE_STOPPED)
        {
            error = "Simulation is stopped";
        }
        if (error == null && m_Stepping && !observeOnly)
        {
            error = "Another step is still running";
        }

        var entities = new List<GameObject>();
        var pubs = new List<JointStatePub>();
        if (error == null)
        {
            foreach (string name in names)
            {
                if (!TryFindEntity(name, out GameObject entity))
                {
                    error = $"No entity named '{name}'";
                    break;
                }
                JointStatePub pub = entity.GetComponent<JointStatePub>();
                if (pub != null && (pub.articulationBodies == null || pub.jointName == null)) pub = null;
                // 関節を持たないエンティティ (物体) も観測できる: 関節 0 個 + 基体の姿勢・速度
                entities.Add(entity);
                pubs.Add(pub);
            }
        }

        if (error == null && op == k_OpReset)
        {
            foreach (GameObject entity in entities)
            {
                ResetEntityToInitialState(entity);
            }
        }

        if (error == null && op == k_OpStep)
        {
            for (int i = 0; i < entities.Count; i++)
            {
                JointStateMsg cmd = commands[i];
                if (cmd.name.Length == 0) continue;
                if (pubs[i] == null) { error = $"Entity '{names[i]}' has no joints to command"; break; }
                JointStateSub sub = entities[i].GetComponent<JointStateSub>();
                if (sub == null)
                {
                    error = $"Entity '{names[i]}' has no joint command subscriber";
                    break;
                }
                sub.ApplyCommand(cmd);
            }
            if (error == null && steps > 0)
            {
                if (steps > (ulong)k_MaxStepsPerCall)
                {
                    error = $"steps={steps} exceeds the per-call limit of {k_MaxStepsPerCall}";
                }
                else
                {
                    Task<bool> run = RunSteps(steps, null);
                    while (!run.IsCompleted)
                    {
                        yield return null;
                    }
                    if (!run.Result)
                    {
                        error = "Stepping was interrupted by another state change";
                    }
                }
            }
        }

        if (error != null)
        {
            response = EncodeError(error);
        }
        else
        {
            using (var ms = new MemoryStream())
            using (var w = new BinaryWriter(ms))
            {
                w.Write((byte)0);
                w.Write((ushort)entities.Count);
                for (int i = 0; i < entities.Count; i++)
                {
                    // 消えたエンティティ (ステップ中の despawn) は関節 0 として返す。
                    if (entities[i] == null)
                    {
                        w.Write((ushort)0);
                        for (int z = 0; z < 13; z++) w.Write(0.0);
                        continue;
                    }
                    if (pubs[i] == null)
                    {
                        w.Write((ushort)0);   // 物体: 関節無し、基体の状態だけ
                    }
                    else
                    {
                        JointStateMsg js = BuildObservation(names[i], pubs[i], op == k_OpStep ? steps : 0);
                        w.Write((ushort)js.name.Length);
                        for (int j = 0; j < js.name.Length; j++)
                        {
                            WriteString(w, js.name[j]);
                            w.Write(js.position[j]);
                            w.Write(js.velocity[j]);
                            w.Write(js.effort[j]);
                        }
                    }
                    // 基体の姿勢と速度 (get_entity_state と同じ BuildEntityState、ROS 座標系・world)。
                    EntityStateMsg st = BuildEntityState(entities[i]);
                    w.Write(st.pose.position.x); w.Write(st.pose.position.y); w.Write(st.pose.position.z);
                    w.Write(st.pose.orientation.x); w.Write(st.pose.orientation.y);
                    w.Write(st.pose.orientation.z); w.Write(st.pose.orientation.w);
                    w.Write(st.twist.linear.x); w.Write(st.twist.linear.y); w.Write(st.twist.linear.z);
                    w.Write(st.twist.angular.x); w.Write(st.twist.angular.y); w.Write(st.twist.angular.z);
                }
                // 物理時間 (FixedUpdate の積算)。ステップ数 × fixedDeltaTime とちょうど一致する。
                w.Write(Time.fixedTimeAsDouble);
                response = ms.ToArray();
            }
        }
        req.response = response;
        req.done.Set();
    }

    /// <summary>
    /// SPAWN: spawn_entity サービスと同じ SpawnEntityCore で URDF ファイルをスポーンする。
    /// 学習の準備を ROS 2 なしで済ませるための入口。STOPPED なら PAUSED に移す
    /// (学習は一時停止中に進めるので、スポーン後そのまま STEP できる)。
    /// </summary>
    private IEnumerator HandleSpawnRequest(LearningRequest req)
    {
        string name = "", urdfPath = "";
        double x = 0, y = 0, z = 0, yaw = 0;
        try
        {
            using (var r = new BinaryReader(new MemoryStream(req.payload)))
            {
                r.ReadByte();
                name = ReadString(r);
                urdfPath = ReadString(r);
                x = r.ReadDouble(); y = r.ReadDouble(); z = r.ReadDouble(); yaw = r.ReadDouble();
            }
        }
        catch (Exception e)
        {
            req.response = EncodeError($"malformed spawn request: {e.Message}");
            req.done.Set();
            yield break;
        }
        if (!IsWorldLoaded)
        {
            req.response = EncodeError("No world is loaded");
            req.done.Set();
            yield break;
        }
        if (m_SimulationState == SimulationStateMsg.STATE_STOPPED)
        {
            CancelStepping();
            ApplySimulationState(SimulationStateMsg.STATE_PAUSED);
        }
        var pose = new RosMessageTypes.Geometry.PoseStampedMsg();
        pose.pose.position.x = x; pose.pose.position.y = y; pose.pose.position.z = z;
        pose.pose.orientation.z = Math.Sin(yaw / 2.0); pose.pose.orientation.w = Math.Cos(yaw / 2.0);
        var resource = new ResourceMsg { uri = "file://" + urdfPath, resource_string = "" };
        SpawnResultMsg result = SpawnEntityCore(name, false, resource, "", pose);
        if (result.result.result != ResultMsg.RESULT_OK)
        {
            req.response = EncodeError($"spawn failed ({result.result.result}): {result.result.error_message}");
        }
        else
        {
            using (var ms = new MemoryStream())
            using (var w = new BinaryWriter(ms))
            {
                w.Write((byte)0);
                WriteString(w, result.entity_name);
                req.response = ms.ToArray();
            }
        }
        req.done.Set();
    }

    /// <summary>
    /// SET_POSE: エンティティの基体を ROS 座標の (x, y, z, yaw) へ置き直し、速度を 0 にする。
    /// 記録しているスポーン姿勢も更新するので、以後の RESET はここへ戻る (エピソードごとの初期配置のばらつき用)。
    /// 応答は RESET と同じ形 (そのエンティティ 1 つの状態 + 物理時間)。
    /// </summary>
    private void HandleSetPoseRequest(LearningRequest req)
    {
        string name = "";
        double x = 0, y = 0, z = 0, yaw = 0;
        try
        {
            using (var r = new BinaryReader(new MemoryStream(req.payload)))
            {
                r.ReadByte();
                name = ReadString(r);
                x = r.ReadDouble(); y = r.ReadDouble(); z = r.ReadDouble(); yaw = r.ReadDouble();
            }
        }
        catch (Exception e)
        {
            req.response = EncodeError($"malformed set_pose request: {e.Message}");
            req.done.Set();
            return;
        }
        if (!IsWorldLoaded) { req.response = EncodeError("No world is loaded"); req.done.Set(); return; }
        if (!TryFindEntity(name, out GameObject entity)) { req.response = EncodeError($"No entity named '{name}'"); req.done.Set(); return; }
        // spawn_entity と同じ変換 (ROS x, y, z → Unity -y, z, x; yaw は z 軸まわり)
        Vector3 pos = new Vector3((float)-y, (float)z, (float)x);
        Quaternion rot = ConvertQuaternion(new Quaternion(0f, 0f, (float)Math.Sin(yaw / 2.0), (float)Math.Cos(yaw / 2.0)));
        m_EntityInitialPose[entity.name] = pos;
        m_EntityInitialRotation[entity.name] = rot;
        ResetArticulationState(entity);
        PlaceEntityRootBodies(entity, pos, rot, true);
        RespondWithEntityState(req, entity);
    }

    /// <summary>
    /// SET_JOINTS: 関節を指定の位置 (rad / m) へ直接置き、速度を 0 にし、駆動目標 (サーボモデルの指令も) を同じ値にする。
    /// 学習のエピソード開始姿勢をばらつかせる用。共有シーンでは「目標を送って整定を待つ」と他の env の物理も
    /// 進んでしまうので、物理を進めずに置く。名前の無い関節はそのまま。応答は RESET と同じ形 (1 エンティティ)。
    /// </summary>
    private void HandleSetJointsRequest(LearningRequest req)
    {
        string name = "";
        var joints = new List<string>();
        var values = new List<double>();
        try
        {
            using (var r = new BinaryReader(new MemoryStream(req.payload)))
            {
                r.ReadByte();
                name = ReadString(r);
                int m = r.ReadUInt16();
                for (int i = 0; i < m; i++) { joints.Add(ReadString(r)); values.Add(r.ReadDouble()); }
            }
        }
        catch (Exception e)
        {
            req.response = EncodeError($"malformed set_joints request: {e.Message}");
            req.done.Set();
            return;
        }
        if (!IsWorldLoaded) { req.response = EncodeError("No world is loaded"); req.done.Set(); return; }
        if (!TryFindEntity(name, out GameObject entity)) { req.response = EncodeError($"No entity named '{name}'"); req.done.Set(); return; }
        JointStatePub pub = entity.GetComponent<JointStatePub>();
        if (pub == null || pub.articulationBodies == null || pub.jointName == null)
        {
            req.response = EncodeError($"Entity '{name}' has no joints");
            req.done.Set();
            return;
        }
        JointStateSub sub = entity.GetComponent<JointStateSub>();
        for (int i = 0; i < joints.Count; i++)
        {
            int idx = Array.IndexOf(pub.jointName, joints[i]);
            if (idx < 0 || idx >= pub.articulationBodies.Length)
            {
                req.response = EncodeError($"Entity '{name}' has no joint '{joints[i]}'");
                req.done.Set();
                return;
            }
            ArticulationBody ab = pub.articulationBodies[idx];
            if (ab == null || ab.dofCount < 1) continue;
            float v = (float)values[i];
            ab.linearVelocity = Vector3.zero;
            ab.angularVelocity = Vector3.zero;
            var jp = ab.jointPosition; var jv = ab.jointVelocity; var jf = ab.jointForce;
            jp[0] = v; jv[0] = 0f; jf[0] = 0f;
            ab.jointPosition = jp; ab.jointVelocity = jv; ab.jointForce = jf;
            ArticulationDrive drive = ab.xDrive;
            drive.target = ab.jointType == ArticulationJointType.PrismaticJoint ? v : v * Mathf.Rad2Deg;
            drive.targetVelocity = 0f;
            ab.xDrive = drive;
            ServoJointModel servo = ab.GetComponent<ServoJointModel>();
            if (servo != null) { servo.ResetState(); servo.SetCommand(v, 0f); }
        }
        pub.ResetFeedback();   // 速度は位置差分なので、置いた直後の偽の速度を出さない
        ForgetStepObserveBaseline(entity);
        RespondWithEntityState(req, entity);
    }

    /// <summary>
    /// SET_DYNAMICS: エンティティの質量 (全リンク)、摩擦 (全コライダ)、駆動ゲイン (全関節の stiffness/damping) を
    /// スポーン時の値に対する倍率で変える。摩擦は倍率ではなく静・動摩擦係数の値 (負なら変えない、結合は average)。
    /// 学習の domain randomization 用にエピソードごとに呼ぶ。基準値は最初の呼び出しで控える。
    /// </summary>
    private void HandleSetDynamicsRequest(LearningRequest req)
    {
        string name = "";
        double massScale = 1, friction = -1, driveScale = 1;
        try
        {
            using (var r = new BinaryReader(new MemoryStream(req.payload)))
            {
                r.ReadByte();
                name = ReadString(r);
                massScale = r.ReadDouble(); friction = r.ReadDouble(); driveScale = r.ReadDouble();
            }
        }
        catch (Exception e)
        {
            req.response = EncodeError($"malformed set_dynamics request: {e.Message}");
            req.done.Set();
            return;
        }
        if (!IsWorldLoaded) { req.response = EncodeError("No world is loaded"); req.done.Set(); return; }
        if (!TryFindEntity(name, out GameObject entity)) { req.response = EncodeError($"No entity named '{name}'"); req.done.Set(); return; }
        if (!m_DynamicsOriginals.TryGetValue(entity.name, out DynamicsOriginals orig) || orig.masses.Count == 0 && orig.colliders.Count == 0)
        {
            orig = new DynamicsOriginals();
            foreach (ArticulationBody ab in entity.GetComponentsInChildren<ArticulationBody>())
            {
                orig.masses.Add((ab, ab.mass));
                if (ab.dofCount > 0) orig.drives.Add((ab, ab.xDrive.stiffness, ab.xDrive.damping));
            }
            foreach (Collider col in entity.GetComponentsInChildren<Collider>())
            {
                if (!col.isTrigger) orig.colliders.Add((col, col.sharedMaterial));
            }
            m_DynamicsOriginals[entity.name] = orig;
        }
        if (massScale > 0)
        {
            foreach (var (body, mass) in orig.masses) { if (body != null) body.mass = mass * (float)massScale; }
        }
        if (driveScale > 0)
        {
            foreach (var (body, stiffness, damping) in orig.drives)
            {
                if (body == null) continue;
                ArticulationDrive d = body.xDrive;
                d.stiffness = stiffness * (float)driveScale; d.damping = damping * (float)driveScale;
                body.xDrive = d;
            }
        }
        if (friction >= 0)
        {
            var mat = new PhysicsMaterial(entity.name + "_dr") { staticFriction = (float)friction, dynamicFriction = (float)friction, frictionCombine = PhysicsMaterialCombine.Average };
            foreach (var (col, _) in orig.colliders) { if (col != null) col.sharedMaterial = mat; }
        }
        else
        {
            foreach (var (col, material) in orig.colliders) { if (col != null) col.sharedMaterial = material; }
        }
        RespondWithEntityState(req, entity);
    }

    /// <summary>1 エンティティの状態 (RESET / SET_POSE / SET_JOINTS の応答形) を書く。</summary>
    private void RespondWithEntityState(LearningRequest req, GameObject entity)
    {
        JointStatePub pub = entity.GetComponent<JointStatePub>();
        if (pub != null && (pub.articulationBodies == null || pub.jointName == null)) pub = null;
        using (var ms = new MemoryStream())
        using (var w = new BinaryWriter(ms))
        {
            w.Write((byte)0);
            w.Write((ushort)1);
            if (pub == null)
            {
                w.Write((ushort)0);
            }
            else
            {
                JointStateMsg js = BuildObservation(entity.name, pub, 0);
                w.Write((ushort)js.name.Length);
                for (int j = 0; j < js.name.Length; j++) { WriteString(w, js.name[j]); w.Write(js.position[j]); w.Write(js.velocity[j]); w.Write(js.effort[j]); }
            }
            EntityStateMsg st = BuildEntityState(entity);
            w.Write(st.pose.position.x); w.Write(st.pose.position.y); w.Write(st.pose.position.z);
            w.Write(st.pose.orientation.x); w.Write(st.pose.orientation.y); w.Write(st.pose.orientation.z); w.Write(st.pose.orientation.w);
            w.Write(st.twist.linear.x); w.Write(st.twist.linear.y); w.Write(st.twist.linear.z);
            w.Write(st.twist.angular.x); w.Write(st.twist.angular.y); w.Write(st.twist.angular.z);
            w.Write(Time.fixedTimeAsDouble);
            req.response = ms.ToArray();
        }
        req.done.Set();
    }

    /// <summary>
    /// 関節をゼロ姿勢へ、基体をスポーン時の姿勢へ戻す。ResetAllEntitiesState と同じ手順を
    /// 1 エンティティに対して行う (学習のエピソード開始用)。
    /// </summary>
    private void ResetEntityToInitialState(GameObject entity)
    {
        Vector3 initialPosition;
        Quaternion initialRotation;
        bool hasPosition = m_EntityInitialPose.TryGetValue(entity.name, out initialPosition);
        bool hasRotation = m_EntityInitialRotation.TryGetValue(entity.name, out initialRotation);
        if (!hasPosition || !hasRotation)
        {
            initialPosition = entity.transform.position;
            initialRotation = entity.transform.rotation;
        }
        ResetArticulationState(entity);
        PlaceEntityRootBodies(entity, initialPosition, initialRotation, true);
    }

    private static byte[] EncodeError(string message)
    {
        using (var ms = new MemoryStream())
        using (var w = new BinaryWriter(ms))
        {
            w.Write((byte)1);
            WriteString(w, message);
            return ms.ToArray();
        }
    }

    private static string ReadString(BinaryReader r)
    {
        int len = r.ReadUInt16();
        return Encoding.UTF8.GetString(r.ReadBytes(len));
    }

    private static void WriteString(BinaryWriter w, string s)
    {
        byte[] b = Encoding.UTF8.GetBytes(s ?? "");
        w.Write((ushort)b.Length);
        w.Write(b);
    }
}
