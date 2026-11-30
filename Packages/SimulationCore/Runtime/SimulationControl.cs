using System;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Xml;
using System.Threading.Tasks;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.SceneManagement;
using Unity.Robotics.UrdfImporter;
using Unity.Robotics.UrdfImporter.Control;
using UnitySensors.Sensor.Camera;
using UnitySensors.Sensor.LiDAR;
using UnitySensors.Sensor.IMU;
using UnitySensors.Sensor.Contact;
using UnitySensors.Sensor.GNSS;
using UnitySensors.Sensor.MagneticGuide;
using UnitySensors.DataType.Sensor;
using UnitySensors.DataType.LiDAR;
using UnitySensors.DataType.Geometry;
using UnitySensors.ROS.Publisher.Camera;
using UnitySensors.ROS.Publisher.Sensor;
using UnitySensors.ROS.Publisher.Std;
using UnitySensors.ROS.Publisher.Geometry;
using UnitySensors.ROS.Serializer.Sensor;
using UnitySensors.ROS.Serializer.Std;
using UnitySensors.ROS.Serializer.Geometry;
using UnitySensors.ROS.Serializer.PointCloud;
using UnitySensors.ROS.Serializer.Image;

using RosMessageTypes.SimulationInterfaces;
using Unity.Robotics.Core;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;

using UnityMeshImporter;
using NaughtyWaterBuoyancy;
using Hydrodynamics;
using Aerodynamics;
using UrdfProperties;

public class FileLogger
{
    private static string logFilePath = "debug_log.txt";

    public static void Log(string message)
    {
        File.AppendAllText(logFilePath, message + "\n");
    }
}

public partial class SimulationControl : MonoBehaviour
{
    [SerializeField]
    string m_SetSimulationStateServiceName = "set_simulation_state";
    [SerializeField]
    string m_GetSimulationStateServiceName = "get_simulation_state";
    [SerializeField]
    string m_ResetSimulationServiceName = "reset_simulation";
    [SerializeField]
    /// <summary>
    /// 再生・ステップ実行時に使う時間倍率 (settings.time_scale で設定)。
    /// 1 = 実時間。ステップ数や物理の刻みは変わらず、壁時計に対する速度だけが変わる。
    /// </summary>
    public static float ConfiguredTimeScale = 1f;
    /// <summary>
    /// ステップ中に 1 フレームで進める物理ステップ数の上限 (settings.stepping_steps_per_frame)。
    /// 1 = 従来どおり。StepRoutine 参照。
    /// </summary>
    public static int ConfiguredStepsPerFrame = 1;
    /// <summary>これまでに回った FixedUpdate の回数。StepRoutine がチャンク進行の進捗に使う。</summary>
    private ulong m_FixedStepsRun;

    string m_StepSimulationServiceName = "step_simulation";
    [SerializeField]
    string m_SpawnEntityServiceName = "spawn_entity";
    [SerializeField]
    string m_SpawnEntitiesServiceName = "spawn_entities";
    [SerializeField]
    string m_GetSimulatorFeaturesServiceName = "get_simulator_features";
    [SerializeField]
    string m_DeleteEntityServiceName = "delete_entity";
    [SerializeField]
    string m_GetEntitiesServiceName = "get_entities";
    [SerializeField]
    string m_GetEntitiesStatesServiceName = "get_entities_states";
    [SerializeField]
    string m_GetEntityStateServiceName = "get_entity_state";
    [SerializeField]
    string m_SetEntityStateServiceName = "set_entity_state";
    [SerializeField]
    string m_GetEntityInfoServiceName = "get_entity_info";
    [SerializeField]
    string m_SetEntityInfoServiceName = "set_entity_info";
    [SerializeField]
    string m_GetEntityBoundsServiceName = "get_entity_bounds";
    [SerializeField]
    string m_GetSpawnablesServiceName = "get_spawnables";
    [SerializeField]
    string m_GetNamedPosesServiceName = "get_named_poses";
    [SerializeField]
    string m_GetNamedPoseBoundsServiceName = "get_named_pose_bounds";
    [SerializeField]
    string m_LoadWorldServiceName = "load_world";
    [SerializeField]
    string m_UnloadWorldServiceName = "unload_world";
    [SerializeField]
    string m_GetCurrentWorldServiceName = "get_current_world";
    [SerializeField]
    string m_GetAvailableWorldsServiceName = "get_available_worlds";
    [SerializeField]
    string m_SimulateStepsActionName = "simulate_steps";

    [Header("再生/停止 Button の Image コンポーネント")]
    public Image playStopImage;

    [Header("差し替え用スプライト")]
    public Sprite playIcon;
    public Sprite stopIcon;

    private byte m_SimulationState = new byte();
    private List<GameObject> m_EntityList = new List<GameObject>();
    // Entityの初期位置姿勢を保持する辞書
    private Dictionary<string, Vector3> m_EntityInitialPose = new Dictionary<string, Vector3>();
    /// <summary>
    /// root ArticulationBody ごとの、エンティティのルート GameObject 基準のスポーン時相対姿勢。
    /// reset_simulation で world 直下の複数 root (fixed 吊り) を含めて元の場所へ戻すために使う。
    /// </summary>
    private readonly Dictionary<ArticulationBody, (Vector3 localPosition, Quaternion localRotation)> m_RootBodyLocalPose =
        new Dictionary<ArticulationBody, (Vector3 localPosition, Quaternion localRotation)>();
    private Dictionary<string, Quaternion> m_EntityInitialRotation = new Dictionary<string, Quaternion>();

    // Entity ごとに、そのスポーンで publisher 登録したトピック名。
    // デスポーン時に登録を解除して、消えたロボットのトピックが
    // ros2 topic list に残り続けないようにする。
    private Dictionary<string, List<string>> m_EntityPublishedTopics = new Dictionary<string, List<string>>();
    // トピックごとの参照数。/tf や /ground_truth は複数ロボットが同じ名前へ
    // publish するので、最後の 1 台が消えるまで解除してはいけない。
    private Dictionary<string, int> m_PublishedTopicRefCount = new Dictionary<string, int>();

    void Start()
    {
        ROSConnection.GetOrCreateInstance().ImplementService<SetSimulationStateRequest, SetSimulationStateResponse>(
            m_SetSimulationStateServiceName,
            SetSimulationState);
        ROSConnection.GetOrCreateInstance().ImplementService<GetSimulationStateRequest, GetSimulationStateResponse>(
            m_GetSimulationStateServiceName,
            GetSimulationState);
        ROSConnection.GetOrCreateInstance().ImplementService<ResetSimulationRequest, ResetSimulationResponse>(
            m_ResetSimulationServiceName,
            ResetSimulation);
        ROSConnection.GetOrCreateInstance().ImplementService<StepSimulationRequest, StepSimulationResponse>(
            m_StepSimulationServiceName,
            StepSimulation);
        ROSConnection.GetOrCreateInstance().ImplementService<SpawnEntityRequest, SpawnEntityResponse>(
            m_SpawnEntityServiceName,
            SpawnEntity);
        ROSConnection.GetOrCreateInstance().ImplementService<SpawnEntitiesRequest, SpawnEntitiesResponse>(
            m_SpawnEntitiesServiceName,
            SpawnEntities);
        ROSConnection.GetOrCreateInstance().ImplementService<GetSimulatorFeaturesRequest, GetSimulatorFeaturesResponse>(
            m_GetSimulatorFeaturesServiceName,
            GetSimulatorFeatures);

        // エンティティ系 (SimulationEntityServices.cs)
        ROSConnection.GetOrCreateInstance().ImplementService<DeleteEntityRequest, DeleteEntityResponse>(
            m_DeleteEntityServiceName,
            DeleteEntity);
        ROSConnection.GetOrCreateInstance().ImplementService<GetEntitiesRequest, GetEntitiesResponse>(
            m_GetEntitiesServiceName,
            GetEntities);
        ROSConnection.GetOrCreateInstance().ImplementService<GetEntitiesStatesRequest, GetEntitiesStatesResponse>(
            m_GetEntitiesStatesServiceName,
            GetEntitiesStates);
        ROSConnection.GetOrCreateInstance().ImplementService<GetEntityStateRequest, GetEntityStateResponse>(
            m_GetEntityStateServiceName,
            GetEntityState);
        ROSConnection.GetOrCreateInstance().ImplementService<SetEntityStateRequest, SetEntityStateResponse>(
            m_SetEntityStateServiceName,
            SetEntityState);
        ROSConnection.GetOrCreateInstance().ImplementService<GetEntityInfoRequest, GetEntityInfoResponse>(
            m_GetEntityInfoServiceName,
            GetEntityInfo);
        ROSConnection.GetOrCreateInstance().ImplementService<SetEntityInfoRequest, SetEntityInfoResponse>(
            m_SetEntityInfoServiceName,
            SetEntityInfo);
        ROSConnection.GetOrCreateInstance().ImplementService<GetEntityBoundsRequest, GetEntityBoundsResponse>(
            m_GetEntityBoundsServiceName,
            GetEntityBounds);
        ROSConnection.GetOrCreateInstance().ImplementService<GetSpawnablesRequest, GetSpawnablesResponse>(
            m_GetSpawnablesServiceName,
            GetSpawnables);
        ROSConnection.GetOrCreateInstance().ImplementService<GetNamedPosesRequest, GetNamedPosesResponse>(
            m_GetNamedPosesServiceName,
            GetNamedPoses);
        ROSConnection.GetOrCreateInstance().ImplementService<GetNamedPoseBoundsRequest, GetNamedPoseBoundsResponse>(
            m_GetNamedPoseBoundsServiceName,
            GetNamedPoseBounds);

        // world 系 (SimulationWorldServices.cs)
        ROSConnection.GetOrCreateInstance().ImplementService<LoadWorldRequest, LoadWorldResponse>(
            m_LoadWorldServiceName,
            LoadWorld);
        ROSConnection.GetOrCreateInstance().ImplementService<UnloadWorldRequest, UnloadWorldResponse>(
            m_UnloadWorldServiceName,
            UnloadWorld);
        ROSConnection.GetOrCreateInstance().ImplementService<GetCurrentWorldRequest, GetCurrentWorldResponse>(
            m_GetCurrentWorldServiceName,
            GetCurrentWorld);
        ROSConnection.GetOrCreateInstance().ImplementService<GetAvailableWorldsRequest, GetAvailableWorldsResponse>(
            m_GetAvailableWorldsServiceName,
            GetAvailableWorlds);

        // アクション (SimulationWorldServices.cs)
        ROSConnection.GetOrCreateInstance().ImplementAction<SimulateStepsGoal, SimulateStepsResult>(
            m_SimulateStepsActionName,
            SimulateSteps);

        // simulation_extra_interfaces の外乱注入 (SimulationDisturbances.cs) と
        // 衝突記録 (SimulationContacts.cs)
        ImplementDisturbanceServices();
        ImplementContactServices();
        ImplementLearningServices();

        // /clock の publisher。ロボット単位ではなくシミュレータ全体で 1 本の
        // グローバルトピックなので、スポーン時ではなくここで 1 度だけ取り付ける。
        // TrackPublishedTopic には通さない (名前空間を付けず、デスポーンや
        // reset_simulation でも解除しない)。シーンファイル (YAML) の手編集は
        // 事故りやすいので、常駐コンポーネントはコードから足す。
        if (GetComponent<ClockPub>() == null)
        {
            gameObject.AddComponent<ClockPub>();
        }

        // 起動直後の組み込みシーンをロード済みワールドとして登録する。
        // これをやらないと GetCurrentWorld が「ワールド無し」になり、
        // 起動直後が STATE_STOPPED という従来の挙動とも食い違う。
        InitializeWorld();
        SimulationResources.Reload();

        // URDF の mesh 参照が URDF ファイルの隣に無いとき (resource_string で渡された
        // 定義や、別パッケージを指す package://) の探索先。Gazebo の
        // GZ_SIM_RESOURCE_PATH にあたるものを URDF Importer へ渡している。
        UrdfAssetPathHandler.SetSearchPaths(SimulationResources.SpawnablePaths);

        m_SimulationState = SimulationStateMsg.STATE_STOPPED;
        Time.timeScale = 0f;
    }

    private SetSimulationStateResponse SetSimulationState(SetSimulationStateRequest request)
    {
        var response = new SetSimulationStateResponse();
        // Result.msg の規約では成功は RESULT_OK (1)。既定値の 0 は
        // RESULT_FEATURE_UNSUPPORTED なので、明示的に上書きする。
        response.result.result = ResultMsg.RESULT_OK;

        if (request.state.state == m_SimulationState)
        {
            response.result.result = SetSimulationStateResponse.ALREADY_IN_TARGET_STATE;
            response.result.error_message = "Already in requested state";
            return response;
        }

        // SimulationState.msg では STATE_NO_WORLD は「シミュレーションが不活性で
        // 開始も停止も一時停止もできない」状態。LoadWorld を経ずに動かそうとする
        // 要求はここで弾く。QUITTING だけはワールドの有無に関係なく通す。
        if (!IsWorldLoaded && request.state.state != SimulationStateMsg.STATE_QUITTING)
        {
            response.result.result = SetSimulationStateResponse.INCORRECT_TRANSITION;
            response.result.error_message = "No world is loaded; call load_world first";
            return response;
        }
        if (request.state.state == SimulationStateMsg.STATE_NO_WORLD ||
            request.state.state == SimulationStateMsg.STATE_LOADING_WORLD)
        {
            // この 2 つはワールドの読み書きの結果として入る状態で、外から指定して
            // 遷移するものではない。
            response.result.result = SetSimulationStateResponse.INCORRECT_TRANSITION;
            response.result.error_message =
                "STATE_NO_WORLD / STATE_LOADING_WORLD are set by the world interfaces, not by this service";
            return response;
        }

        if (request.state.state != SimulationStateMsg.STATE_STOPPED &&
            request.state.state != SimulationStateMsg.STATE_PLAYING &&
            request.state.state != SimulationStateMsg.STATE_PAUSED &&
            request.state.state != SimulationStateMsg.STATE_QUITTING)
        {
            response.result.result = SetSimulationStateResponse.INCORRECT_TRANSITION;
            response.result.error_message = "Invalid simulation state requested";
            return response;
        }

        // 進行中の step_simulation は、こちらが timeScale を決め直す前に降ろす。
        CancelStepping();

        byte previousState = m_SimulationState;
        float previousTimeScale = Time.timeScale;
        try
        {
            ApplySimulationState(request.state.state);
        }
        catch (Exception e)
        {
            // 遷移の途中で落ちた。例外をそのまま抜けさせるとサービスが応答を返さず、
            // 呼び出し側は延々と待つことになる (原因も伝わらない)。状態を戻したうえで
            // STATE_TRANSITION_ERROR として返す。
            Debug.LogError($"Failed to enter state {request.state.state}: {e}");
            m_SimulationState = previousState;
            Time.timeScale = previousTimeScale;
            response.result.result = SetSimulationStateResponse.STATE_TRANSITION_ERROR;
            response.result.error_message =
                $"Failed to enter state {request.state.state}: {e.Message}";
            return response;
        }

        if (m_SimulationState != request.state.state)
        {
            // 例外は出なかったが要求した状態になっていない。
            response.result.result = SetSimulationStateResponse.STATE_TRANSITION_ERROR;
            response.result.error_message =
                $"Requested state {request.state.state} but ended up in {m_SimulationState}";
            return response;
        }
        return response;
    }

    /// <summary>
    /// 状態遷移の実体。呼び出し側で値の妥当性は確かめてある。
    /// </summary>
    private void ApplySimulationState(byte state)
    {
        if (state == SimulationStateMsg.STATE_STOPPED)
        {
            m_SimulationState = state;
            Time.timeScale = 0f;
            SetPlayStopIcon(playIcon);
            DespawnAllEntities();
        }
        else if (state == SimulationStateMsg.STATE_PLAYING)
        {
            m_SimulationState = state;
            Time.timeScale = ConfiguredTimeScale;
            SetPlayStopIcon(stopIcon);
        }
        else if (state == SimulationStateMsg.STATE_PAUSED)
        {
            m_SimulationState = state;
            Time.timeScale = 0f;
            SetPlayStopIcon(playIcon);
        }
        else if (state == SimulationStateMsg.STATE_QUITTING)
        {
            m_SimulationState = state;
            Application.Quit();
        }
    }

    /// <summary>
    /// 再生/停止ボタンの絵を差し替える。UI が繋がっていないシーンでも落ちないようにする。
    /// </summary>
    /// <remarks>
    /// ここが素の代入だったころは、playStopImage 未設定のシーンで
    /// NullReferenceException がサービスハンドラを突き抜け、応答が返らないまま
    /// 呼び出し側が待ち続けていた。
    /// </remarks>
    private void SetPlayStopIcon(Sprite sprite)
    {
        if (playStopImage != null)
        {
            playStopImage.sprite = sprite;
        }
    }

    public void StartStopSimulation()
    {
        // 画面のボタンからの操作でも、進行中の step_simulation は先に降ろす。
        // 残しておくと、コルーチンが後から timeScale を 0 に戻して再生が止まる。
        CancelStepping();

        if (m_SimulationState == SimulationStateMsg.STATE_PAUSED || m_SimulationState == SimulationStateMsg.STATE_STOPPED)
        {
            m_SimulationState = SimulationStateMsg.STATE_PLAYING;
            Time.timeScale = ConfiguredTimeScale;
            SetPlayStopIcon(stopIcon);
        }
        else
        {
            m_SimulationState = SimulationStateMsg.STATE_PAUSED;
            Time.timeScale = 0f;
            ResetAllEntitiesState();
            SetPlayStopIcon(playIcon);
        }
    }
    public void PauseSimulation()
    {
        CancelStepping();

        if (m_SimulationState == SimulationStateMsg.STATE_PLAYING)
        {
            m_SimulationState = SimulationStateMsg.STATE_PAUSED;
            Time.timeScale = 0f;
            SetPlayStopIcon(playIcon);
        }
    }

    private GetSimulationStateResponse GetSimulationState(GetSimulationStateRequest request)
    {
        var response = new GetSimulationStateResponse();
        response.result.result = ResultMsg.RESULT_OK;
        response.state.state = m_SimulationState;
        return response;
    }

    private ResetSimulationResponse ResetSimulation(ResetSimulationRequest request)
    {
        var response = new ResetSimulationResponse();
        response.result.result = ResultMsg.RESULT_OK;

        if (!IsWorldLoaded)
        {
            response.result.result = ResultMsg.RESULT_INCORRECT_STATE;
            response.result.error_message = "No world is loaded; call load_world first";
            return response;
        }

        // リセット中に物理が進むと、姿勢を書き戻している途中でソルバが回る。
        // いったん止めて作業し、終わったら呼ばれる前の実行状態へ戻す。
        //
        // 以前はここで STATE_STOPPED に落としきりだった。そうすると再生中に
        // リセットしたあと誰かが明示的に play を呼ぶまで物理が止まったままで、
        // 「リセットしたら試合が再開しない」ことになる。
        //
        // simulation_interfaces は ResetSimulation と実行状態の関係を規定して
        // いない。SimulationState.msg にあるのは STATE_STOPPED が「一時停止 +
        // リセット」に等しいという定義だけで、その逆 (リセットしたら停止する)
        // は書かれていない。参照実装である Gazebo (ros_gz) の reset_simulation は
        //     gz_request.set_pause(this->gz_proxy_->Paused());
        // と現在の一時停止状態をそのまま載せ直していて、リセットでは再生/一時停止を
        // 変えない。gz-sim の WorldControl でも pause と reset は独立したフィールドで、
        // Gazebo Classic でも reset_world と pause_physics は別サービスだった。
        // リセットと再生/停止は直交した操作、という扱いに合わせる。
        CancelStepping();
        byte stateBeforeReset = m_SimulationState;
        Time.timeScale = 0f;

        if (request.scope == ResetSimulationRequest.SCOPE_DEFAULT)
        {
            request.scope = ResetSimulationRequest.SCOPE_ALL;
        }

        if ((request.scope & ResetSimulationRequest.SCOPE_TIME) == ResetSimulationRequest.SCOPE_TIME)
        {
            Clock.ResetTime();
        }
        if ((request.scope & ResetSimulationRequest.SCOPE_STATE) == ResetSimulationRequest.SCOPE_STATE)
        {
            // SCOPE_SPAWNED も一緒に立っている場合、どうせ全部消えるので
            // 状態を戻す意味がない。
            if ((request.scope & ResetSimulationRequest.SCOPE_SPAWNED) != ResetSimulationRequest.SCOPE_SPAWNED)
            {
                ResetAllEntitiesState();
            }
        }
        if ((request.scope & ResetSimulationRequest.SCOPE_SPAWNED) == ResetSimulationRequest.SCOPE_SPAWNED)
        {
            DespawnAllEntities();
        }

        RestoreSimulationState(stateBeforeReset);
        return response;
    }

    /// <summary>
    /// リセット前の実行状態へ戻す。
    /// </summary>
    /// <remarks>
    /// ApplySimulationState は使えない。あちらの STATE_STOPPED は仕様どおり
    /// DespawnAllEntities を伴うので、リセット後の復元に使うとスポーン済みの
    /// エンティティまで消えてしまう。ここが必要なのは timeScale とアイコンだけ。
    /// </remarks>
    private void RestoreSimulationState(byte state)
    {
        m_SimulationState = state;
        if (state == SimulationStateMsg.STATE_PLAYING)
        {
            Time.timeScale = ConfiguredTimeScale;
            SetPlayStopIcon(stopIcon);
        }
        else
        {
            Time.timeScale = 0f;
            SetPlayStopIcon(playIcon);
        }
    }

    /// <summary>
    /// get_simulator_features サービス。このシミュレータが実際に実装している機能だけを申告する。
    /// </summary>
    /// <remarks>
    /// simulation_interfaces は「その機能が使えるかは GetSimulatorFeatures で確認せよ」という
    /// 建て付けなので、ここは実装状況と必ず揃えること。未実装のものを載せると、
    /// クライアントは使えると判断して呼びに行ってしまう。
    /// </remarks>
    private GetSimulatorFeaturesResponse GetSimulatorFeatures(GetSimulatorFeaturesRequest request)
    {
        var response = new GetSimulatorFeaturesResponse();
        response.features.features = new ushort[]
        {
            SimulatorFeaturesMsg.SPAWNING,                  // spawn_entity
            SimulatorFeaturesMsg.SPAWNING_ENTITIES,         // spawn_entities
            SimulatorFeaturesMsg.SPAWNING_RESOURCE_STRING,  // entity_resource.resource_string
            SimulatorFeaturesMsg.DELETING,                  // delete_entity
            SimulatorFeaturesMsg.SPAWNABLES,                // get_spawnables
            SimulatorFeaturesMsg.NAMED_POSES,               // get_named_poses
            SimulatorFeaturesMsg.POSE_BOUNDS,               // get_named_pose_bounds
            SimulatorFeaturesMsg.ENTITY_STATE_GETTING,      // get_entity_state / get_entities_states
            SimulatorFeaturesMsg.ENTITY_STATE_SETTING,      // set_entity_state
            SimulatorFeaturesMsg.ENTITY_INFO_GETTING,       // get_entity_info
            SimulatorFeaturesMsg.ENTITY_INFO_SETTING,       // set_entity_info
            SimulatorFeaturesMsg.ENTITY_CATEGORIES,         // EntityFilters.categories
            SimulatorFeaturesMsg.ENTITY_TAGS,               // EntityFilters.tags
            SimulatorFeaturesMsg.ENTITY_BOUNDS,             // get_entity_bounds
            SimulatorFeaturesMsg.ENTITY_BOUNDS_BOX,         // EntityFilters.bounds の TYPE_BOX
            SimulatorFeaturesMsg.ENTITY_BOUNDS_CONVEX,      // EntityFilters.bounds の TYPE_CONVEX_HULL
            SimulatorFeaturesMsg.SIMULATION_RESET,          // reset_simulation
            SimulatorFeaturesMsg.SIMULATION_RESET_TIME,     // SCOPE_TIME
            SimulatorFeaturesMsg.SIMULATION_RESET_STATE,    // SCOPE_STATE
            SimulatorFeaturesMsg.SIMULATION_RESET_SPAWNED,  // SCOPE_SPAWNED
            SimulatorFeaturesMsg.SIMULATION_STATE_GETTING,  // get_simulation_state
            SimulatorFeaturesMsg.SIMULATION_STATE_SETTING,  // set_simulation_state
            SimulatorFeaturesMsg.SIMULATION_STATE_PAUSE,    // STATE_PAUSED への遷移
            SimulatorFeaturesMsg.STEP_SIMULATION_SINGLE,    // step_simulation (steps = 1)
            SimulatorFeaturesMsg.STEP_SIMULATION_MULTIPLE,  // step_simulation (steps > 1)
            SimulatorFeaturesMsg.STEP_SIMULATION_ACTION,    // simulate_steps アクション
            SimulatorFeaturesMsg.WORLD_LOADING,             // load_world
            SimulatorFeaturesMsg.WORLD_RESOURCE_STRING,     // load_world の resource_string
            SimulatorFeaturesMsg.WORLD_TAGS,                // ワールドのタグと絞り込み
            SimulatorFeaturesMsg.WORLD_UNLOADING,           // unload_world
            SimulatorFeaturesMsg.WORLD_INFO_GETTING,        // get_current_world
            SimulatorFeaturesMsg.AVAILABLE_WORLDS,          // get_available_worlds
        };
        response.features.spawn_formats = new string[] { "urdf" };
        response.features.custom_info =
            "Unity_ROS2_Robot_Simulator. Mesh files (obj/stl/dae) can also be spawned by uri. " +
            "Worlds are ObjectSpawner scene JSON files or a static subset of SDF (.sdf/.world); " +
            "spawnable, world and named-pose sources come from simulation_resources.json.";
        return response;
    }

    /// <summary>
    /// spawn_entity サービス。simulation_interfaces 2.0.0 以降は SpawnEntities が推奨で
    /// こちらは deprecated 扱いだが、単体スポーンの入口として残っている。
    /// </summary>
    private SpawnEntityResponse SpawnEntity(SpawnEntityRequest request)
    {
        SpawnResultMsg result = SpawnEntityCore(
            request.name, request.allow_renaming, request.entity_resource,
            request.entity_namespace, request.initial_pose);

        // SpawnResult と SpawnEntity レスポンスは同じ追加コード (101-109) を共有する
        var response = new SpawnEntityResponse();
        response.result = result.result;
        response.entity_name = result.entity_name;
        return response;
    }

    /// <summary>
    /// spawn_entities サービス (simulation_interfaces 2.0.0 で追加)。
    /// </summary>
    /// <remarks>
    /// 1 件でも失敗したら result は ENTITIES_SPAWN_FAILED になり、個々の成否は
    /// results[i] に入る。途中で失敗しても残りの要求は続行する: 部分的に成功した
    /// シーンを呼び出し側が results から把握できるほうが、途中で止めて何が生成
    /// されたか分からなくなるより扱いやすい。
    /// </remarks>
    private SpawnEntitiesResponse SpawnEntities(SpawnEntitiesRequest request)
    {
        var response = new SpawnEntitiesResponse();
        int count = request.spawn_requests != null ? request.spawn_requests.Length : 0;
        response.results = new SpawnResultMsg[count];

        bool anyFailed = false;
        for (int i = 0; i < count; i++)
        {
            SpawnEntityMsg spawnRequest = request.spawn_requests[i];
            SpawnResultMsg result = SpawnEntityCore(
                spawnRequest.name, spawnRequest.allow_renaming, spawnRequest.entity_resource,
                spawnRequest.entity_namespace, spawnRequest.initial_pose);
            response.results[i] = result;
            if (result.result.result != ResultMsg.RESULT_OK)
            {
                anyFailed = true;
            }
        }

        if (anyFailed)
        {
            response.result.result = SpawnEntitiesResponse.ENTITIES_SPAWN_FAILED;
            response.result.error_message = "At least one spawn request failed; see results";
        }
        else
        {
            response.result.result = ResultMsg.RESULT_OK;
        }
        return response;
    }

    /// <summary>
    /// 1 体分のスポーン処理。spawn_entity と spawn_entities の共通実装。
    /// Resource をファイルパスへ解決してから本体へ渡す。
    /// </summary>
    /// <remarks>
    /// resource_string で渡された定義は一時ファイルへ書き出してから通常の経路に
    /// 合流させる。URDF Importer もこのクラスの XML 解析もパスを受け取る作りなので、
    /// 文字列専用の経路を別に作るより読み口を 1 本にしたほうが分岐が増えない。
    /// </remarks>
    private SpawnResultMsg SpawnEntityCore(
        string requestedName,
        bool allowRenaming,
        ResourceMsg entityResource,
        string entityNamespace,
        RosMessageTypes.Geometry.PoseStampedMsg initialPose)
    {
        SpawnResultMsg spawnEntityResponse = new SpawnResultMsg();
        spawnEntityResponse.result.result = ResultMsg.RESULT_OK;
        spawnEntityResponse.entity_name = requestedName;

        Debug.Log("Received request for object: " + requestedName);

        if (!IsWorldLoaded)
        {
            // ワールドが降ろされている間は置き場所が無い。
            Debug.LogError("Cannot spawn while no world is loaded");
            spawnEntityResponse.result.result = ResultMsg.RESULT_INCORRECT_STATE;
            spawnEntityResponse.result.error_message = "No world is loaded; call load_world first";
            return spawnEntityResponse;
        }

        // 2.0.0 で uri / resource_string は Resource メッセージへまとめられた。
        string resourceUri = entityResource != null ? entityResource.uri : null;
        string resourceString = entityResource != null ? entityResource.resource_string : null;

        string filePath;
        string resourceLabel;
        string temporaryFile = null;

        if (!string.IsNullOrEmpty(resourceUri))
        {
            Uri uri;
            if (!Uri.TryCreate(resourceUri, UriKind.Absolute, out uri) || !uri.IsFile)
            {
                Debug.LogError("Invalid URI: " + resourceUri);
                spawnEntityResponse.result.result = SpawnResultMsg.RESOURCE_PARSE_ERROR;
                spawnEntityResponse.result.error_message = "Invalid URI: " + resourceUri;
                return spawnEntityResponse;
            }
            filePath = uri.LocalPath;
            resourceLabel = resourceUri;

            if (!File.Exists(filePath))
            {
                Debug.LogError("Resource file not found: " + filePath);
                spawnEntityResponse.result.result = SpawnResultMsg.MISSING_ASSETS;
                spawnEntityResponse.result.error_message = "Resource file not found: " + filePath;
                return spawnEntityResponse;
            }
        }
        else if (!string.IsNullOrEmpty(resourceString))
        {
            if (!TryWriteTemporaryUrdf(resourceString, out temporaryFile, out string writeError))
            {
                Debug.LogError("Cannot materialise resource_string: " + writeError);
                spawnEntityResponse.result.result = ResultMsg.RESULT_OPERATION_FAILED;
                spawnEntityResponse.result.error_message =
                    "Cannot write resource_string to a temporary file: " + writeError;
                return spawnEntityResponse;
            }
            filePath = temporaryFile;
            resourceLabel = "resource_string";
        }
        else
        {
            Debug.LogError("Neither uri nor resource_string was provided");
            spawnEntityResponse.result.result = SpawnResultMsg.NO_RESOURCE;
            spawnEntityResponse.result.error_message = "Both uri and resource_string are empty";
            return spawnEntityResponse;
        }

        try
        {
            return SpawnEntityFromFile(
                filePath, resourceLabel, requestedName, allowRenaming, entityNamespace, initialPose);
        }
        finally
        {
            if (temporaryFile != null)
            {
                try
                {
                    File.Delete(temporaryFile);
                }
                catch (Exception e)
                {
                    Debug.LogWarning($"Could not delete {temporaryFile}: {e.Message}");
                }
            }
        }
    }

    /// <summary>
    /// resource_string を一時ファイルへ書き出す。
    /// </summary>
    private static bool TryWriteTemporaryUrdf(string contents, out string path, out string error)
    {
        path = null;
        error = null;
        try
        {
            string directory = Path.Combine(Application.temporaryCachePath, "spawn_resource_string");
            Directory.CreateDirectory(directory);
            // 拡張子で URDF と判断する箇所があるので .urdf で書く。
            path = Path.Combine(directory, Guid.NewGuid().ToString("N") + ".urdf");
            File.WriteAllText(path, contents);
            return true;
        }
        catch (Exception e)
        {
            error = e.Message;
            path = null;
            return false;
        }
    }

    /// <summary>ファイルになったリソースから 1 体スポーンする。</summary>
    private SpawnResultMsg SpawnEntityFromFile(
        string filePath,
        string resourceLabel,
        string requestedName,
        bool allowRenaming,
        string entityNamespace,
        RosMessageTypes.Geometry.PoseStampedMsg initialPose)
    {
        SpawnResultMsg spawnEntityResponse = new SpawnResultMsg();
        spawnEntityResponse.result.result = ResultMsg.RESULT_OK;
        spawnEntityResponse.entity_name = requestedName;

        string resourceUri = resourceLabel;

        double robot_x = initialPose.pose.position.x;
        double robot_y = initialPose.pose.position.y;
        double robot_z = initialPose.pose.position.z;
        double q_x = initialPose.pose.orientation.x;
        double q_y = initialPose.pose.orientation.y;
        double q_z = initialPose.pose.orientation.z;
        double q_w = initialPose.pose.orientation.w;

        Debug.Log("Received path: " + filePath);

        if (!filePath.EndsWith(".urdf"))
        {
            var ob = MeshImporter.Load(filePath);
            if (ob == null)
            {
                Debug.LogError("Failed to load object from File.");
                spawnEntityResponse.result.result = SpawnResultMsg.RESOURCE_PARSE_ERROR;
                spawnEntityResponse.result.error_message = "Failed to load object from File.";
                return spawnEntityResponse;
            }
            string meshName;
            if (!TryResolveEntityName(requestedName, ob.name, allowRenaming, out meshName))
            {
                Debug.LogError($"Entity name '{requestedName}' is already taken");
                GameObject.Destroy(ob);
                spawnEntityResponse.result.result = SpawnResultMsg.NAME_NOT_UNIQUE;
                spawnEntityResponse.result.error_message =
                    $"Entity name '{requestedName}' is already taken; set allow_renaming to spawn anyway";
                return spawnEntityResponse;
            }
            ob.name = meshName;
            spawnEntityResponse.entity_name = meshName;

            // オブジェクトの直下のすべての子オブジェクトを取得
            foreach (MeshCollider meshCollider in ob.GetComponentsInChildren<MeshCollider>())
            {
                meshCollider.sharedMesh = meshCollider.gameObject.GetComponent<MeshFilter>().mesh;
            }
            m_EntityList.Add(ob);
            // ロボットの位置・回転設定
            // Unityの座標系は左手系で真上がY軸、URDFの座標系は右手系で真上がZ軸
            // そのため、URDFのZ軸をUnityのY軸に変換する必要がある
            // URDFのX軸をUnityのZ軸に変換する必要がある
            Vector3 newMeshPosition = new Vector3(Convert.ToSingle(-robot_y), Convert.ToSingle(robot_z), Convert.ToSingle(robot_x));
            ob.transform.position = newMeshPosition;
            m_EntityInitialPose[ob.name] = newMeshPosition;
            Quaternion newMeshRotation = ConvertQuaternion(
                new Quaternion(
                    Convert.ToSingle(q_x),
                    Convert.ToSingle(q_y),
                    Convert.ToSingle(q_z),
                    Convert.ToSingle(q_w)
                )
            );
            ob.transform.rotation = newMeshRotation;
            m_EntityInitialRotation[ob.name] = newMeshRotation;
            // メッシュ単体は関節も ROS インターフェースも持たないので「物体」扱い。
            // 分類を変えたい場合は set_entity_info で上書きできる。
            RegisterEntityInfo(ob.name, EntityCategoryMsg.CATEGORY_OBJECT, "Spawned from " + resourceUri);

            return spawnEntityResponse;
        }

        ImportSettings settings = new ImportSettings();
        GameObject robotObject = UrdfRobotExtensions.CreateRuntime(filePath, settings);

        if (robotObject == null)
        {
            Debug.LogError("Failed to load robot from URDF.");
            spawnEntityResponse.result.result = SpawnResultMsg.RESOURCE_PARSE_ERROR;
            spawnEntityResponse.result.error_message = "Failed to load robot from URDF.";
            return spawnEntityResponse;
        }

        // 名前は topic 名 (/<name>/joint_states など) や m_EntityInitialPose の
        // キーになるので、配下の publisher を組み立てる前に確定させる。
        string resolvedName;
        if (!TryResolveEntityName(requestedName, robotObject.name, allowRenaming, out resolvedName))
        {
            Debug.LogError($"Entity name '{requestedName}' is already taken");
            GameObject.Destroy(robotObject);
            spawnEntityResponse.result.result = SpawnResultMsg.NAME_NOT_UNIQUE;
            spawnEntityResponse.result.error_message =
                $"Entity name '{requestedName}' is already taken; set allow_renaming to spawn anyway";
            return spawnEntityResponse;
        }
        robotObject.name = resolvedName;
        spawnEntityResponse.entity_name = resolvedName;

        m_EntityList.Add(robotObject);

        // ロボットの位置・回転設定
        // Unityの座標系は左手系で真上がY軸、URDFの座標系は右手系で真上がZ軸
        // そのため、URDFのZ軸をUnityのY軸に変換する必要がある
        // URDFのX軸をUnityのZ軸に変換する必要がある
        Vector3 newPosition = new Vector3(Convert.ToSingle(-robot_y), Convert.ToSingle(robot_z), Convert.ToSingle(robot_x));
        robotObject.transform.position = newPosition;
        m_EntityInitialPose[robotObject.name] = newPosition;
        Quaternion newRotation = ConvertQuaternion(
                new Quaternion(
                    Convert.ToSingle(q_x),
                    Convert.ToSingle(q_y),
                    Convert.ToSingle(q_z),
                    Convert.ToSingle(q_w)
                )
            );
        robotObject.transform.rotation = newRotation;
        m_EntityInitialRotation[robotObject.name] = newRotation;
        // URDF から作ったものは ros2_control 相当のトピックを持つので「ロボット」扱い。
        RegisterEntityInfo(robotObject.name, EntityCategoryMsg.CATEGORY_ROBOT, "Spawned from " + resourceUri);

        // ベースリンクの設定と、全 root ボディのスポーン姿勢への配置 (world 直下に
        // fixed で吊った URDF では world にボディが無く、子がそれぞれ root になる)。
        PlaceEntityRootBodies(robotObject, newPosition, newRotation, false);
        List<GameObject> childObjectsWithUrdfLink = GetChildObjectsWithComponent<UrdfLink>(robotObject);

        // スポーン直後の関節状態を明示的にゼロへリセットする。
        // ランタイム構築中や TeleportRoot によるルート回転 (spawn yaw) は
        // 関節座標にステップ入力として現れ、1 物理ステップで数十 rad/s の
        // 速度が注入されて多回転・リミット突破・固着の原因になるため、
        // 構築完了とテレポートの後に URDF ゼロ姿勢・速度ゼロへ戻す。
        ResetArticulationState(robotObject);

        // URDFファイルの解析
        XmlDocument xmlDoc = new XmlDocument();
        xmlDoc.Load(filePath);

        // 衝突記録: 全リンクへ ContactReporter を取り付ける (SimulationContacts.cs)
        AttachContactReporters(robotObject);

        // JointState 用の Publisher/Subscriber の設定。
        //
        // 以前は URDF の中身に関わらず無条件で付けていたが、それだと ros2_control を
        // 持たない実体 (投擲物・小道具など) にも publisher が付いてしまう。既定の
        // トピック名は実体をまたいで共通なので、そういう実体を多数スポーンすると
        // 全部が同じ /joint_states・/ground_truth・/tf へ publish することになり、
        // ROS-TCP の送信キュー (トピックごと) を埋めてロボット側の状態まで
        // 巻き添えで捨てられる。必要な実体だけが名乗り出る形にする。
        //
        //   JointStatePub/Sub … ros2_control タグがあるとき
        //   GroundTruthPub    … ros2_control/hardware に ground_truth_topic があるとき
        //
        // ground_truth を出したい実体は param を明示すること。既定名のままだと
        // 名前がぶつかるので、明示を必須にしておく方が事故が少ない。
        XmlNode ros2ControlNode = xmlDoc.SelectSingleNode("//robot/ros2_control");
        XmlNode groundTruthParam = xmlDoc.SelectSingleNode(
            "//robot/ros2_control/hardware/param[@name='ground_truth_topic']");
        JointStatePub jointStatePub =
            ros2ControlNode != null ? robotObject.AddComponent<JointStatePub>() : null;
        JointStateSub jointStateSub =
            ros2ControlNode != null ? robotObject.AddComponent<JointStateSub>() : null;
        GroundTruthPub groundTruthPub =
            groundTruthParam != null ? robotObject.AddComponent<GroundTruthPub>() : null;
        if (ros2ControlNode == null)
        {
            Debug.Log($"'{robotObject.name}' has no <ros2_control>; " +
                      "skipping joint state publisher/subscriber and ground truth");
        }
        else if (groundTruthParam == null)
        {
            Debug.Log($"'{robotObject.name}' has no 'ground_truth_topic' param; " +
                      "skipping ground truth publisher");
        }
        List<GameObject> childObjectsWithArticulationBody = FindArticulationBodyObjectsInChildren(robotObject);
        List<ArticulationBody> articulationBodyList = new List<ArticulationBody>();
        List<string> jointNameList = new List<string>();
        foreach (GameObject child in childObjectsWithArticulationBody)
        {
            ArticulationBody body = child.GetComponent<ArticulationBody>();
            Debug.Log("Received joint type: " + body.jointType);
            if (body.jointType != ArticulationJointType.FixedJoint)
            {
                UrdfJoint urdfJoint = child.GetComponent<UrdfJoint>();
                articulationBodyList.Add(body);
                jointNameList.Add(urdfJoint.jointName);
                // Note: xDrive stiffness/damping is now set by URDF-Importer via <drive> element

                // URDF の <limit velocity> を関節速度の上限へ反映する。放っておくと
                // PhysX 既定の maxJointVelocity (約 4π rad/s) が全関節に効いていて、
                // 高速な車輪や effort 指令での加速がそこで頭打ちになる。
                XmlNode limitNode = xmlDoc.SelectSingleNode(
                    $"//robot/joint[@name='{urdfJoint.jointName}']/limit");
                float velocityLimit = TryParseFloat(limitNode?.Attributes?["velocity"]?.Value, 0f);
                if (velocityLimit > 0f)
                {
                    body.maxJointVelocity = velocityLimit; // rad/s または m/s
                }
            }
        }

        if (jointStatePub != null)
        {
            jointStatePub.articulationBodies = articulationBodyList.ToArray();
            jointStatePub.jointName = jointNameList.ToArray();
            jointStatePub.jointLength = articulationBodyList.Count;
            XmlNode jointStateParam = xmlDoc.SelectSingleNode("//robot/ros2_control/hardware/param[@name='joint_states_topic']");
            if (jointStateParam != null)
            {
                jointStatePub.topicName = jointStateParam.InnerText;
            }
            // URDF 指定が無ければ既定値のままなので、確定してから控える。
            // TrackPublishedTopic は名前空間を適用した名前を返すので必ず代入し直すこと
            // (代入を忘れると publisher だけ名前空間なしのまま登録され、解除対象の
            // 名前ともずれる)。
            jointStatePub.topicName =
                TrackPublishedTopic(robotObject.name, entityNamespace, jointStatePub.topicName);
        }

        if (jointStateSub != null)
        {
            jointStateSub.articulationBodies = articulationBodyList.ToArray();
            jointStateSub.jointName = jointNameList.ToArray();
            jointStateSub.jointLength = articulationBodyList.Count;
            XmlNode jointCommandParam = xmlDoc.SelectSingleNode("//robot/ros2_control/hardware/param[@name='joint_commands_topic']");
            if (jointCommandParam != null)
            {
                jointStateSub.topicName = jointCommandParam.InnerText;
            }
            jointStateSub.topicName = ApplyNamespace(entityNamespace, jointStateSub.topicName);

            // 通信途絶ウォッチドッグ (実機モータドライバのバス断自動停止の再現)。
            // 既定は無効 = 従来どおり最終指令を保持。
            XmlNode commandTimeoutParam = xmlDoc.SelectSingleNode(
                "//robot/ros2_control/hardware/param[@name='command_timeout']");
            jointStateSub.commandTimeout = TryParseFloat(commandTimeoutParam?.InnerText, 0f);
        }

        // ros2_control の <joint><command_interface> を関節ごとに読む。
        // "effort" を宣言した関節はトルク指令モード: xDrive を無効化し、
        // JointStateMsg.effort の値を jointForce として毎ステップ適用する。
        // position/velocity と effort が併記されている場合は従来経路を保つ
        // (実機の ros2_control は排他が普通なので、混在は警告して安全側に倒す)。
        bool[] effortModes = new bool[articulationBodyList.Count];
        bool anyEffortJoint = false;
        XmlNodeList rcJointNodes = xmlDoc.SelectNodes("//robot/ros2_control/joint");
        if (rcJointNodes != null)
        {
            float[] effortLimits = new float[articulationBodyList.Count];
            foreach (XmlNode rcJoint in rcJointNodes)
            {
                string rcJointName = rcJoint.Attributes["name"]?.Value;
                int jointIndex = jointNameList.IndexOf(rcJointName);
                if (jointIndex < 0)
                {
                    continue;
                }

                bool hasEffort = false;
                bool hasPositionOrVelocity = false;
                float interfaceLimit = float.PositiveInfinity;
                foreach (XmlNode ci in rcJoint.SelectNodes("command_interface"))
                {
                    string ciName = ci.Attributes["name"]?.Value;
                    if (ciName == "effort")
                    {
                        hasEffort = true;
                        // <param name="max"> があればクランプに使う (対称とみなす)
                        foreach (XmlNode param in ci.SelectNodes("param"))
                        {
                            if (param.Attributes["name"]?.Value == "max")
                            {
                                float max = Mathf.Abs(TryParseFloat(param.InnerText, 0f));
                                if (max > 0f)
                                {
                                    interfaceLimit = Mathf.Min(interfaceLimit, max);
                                }
                            }
                        }
                    }
                    else if (ciName == "position" || ciName == "velocity")
                    {
                        hasPositionOrVelocity = true;
                    }
                }

                if (!hasEffort)
                {
                    continue;
                }
                if (hasPositionOrVelocity)
                {
                    Debug.LogWarning($"[EffortMode] joint '{rcJointName}' declares effort together with position/velocity command interfaces; keeping the position/velocity path");
                    continue;
                }

                ArticulationBody jointBody = articulationBodyList[jointIndex];
                ArticulationDrive drive = jointBody.xDrive;
                // URDF の <limit effort> (importer が forceLimit に入れる) も上限に取り込む
                if (drive.forceLimit > 0f && drive.forceLimit < float.MaxValue)
                {
                    interfaceLimit = Mathf.Min(interfaceLimit, drive.forceLimit);
                }
                // ドライブを無効化してトルク指令と喧嘩しないようにする。
                // 関節リミット (lowerLimit/upperLimit) はソルバ側で効き続ける。
                drive.stiffness = 0f;
                drive.damping = 0f;
                drive.target = 0f;
                drive.targetVelocity = 0f;
                jointBody.xDrive = drive;

                effortModes[jointIndex] = true;
                effortLimits[jointIndex] = interfaceLimit;
                anyEffortJoint = true;
                Debug.Log($"[EffortMode] joint '{rcJointName}': torque command via jointForce"
                    + (float.IsInfinity(interfaceLimit) ? " (no limit)" : $" (|tau| <= {interfaceLimit})"));
            }
            if (anyEffortJoint && jointStateSub != null)
            {
                jointStateSub.effortModes = effortModes;
                jointStateSub.effortLimits = effortLimits;
            }
        }

        if (groundTruthPub != null)
        {
            groundTruthPub.targetObject = childObjectsWithUrdfLink[0];
            // groundTruthParam があるときだけ publisher を作っているので、ここは必ず通る。
            groundTruthPub.topicName = groundTruthParam.InnerText;
            // ground_truth と tf は参照数で管理するので、素直に両方控えておけばよい。
            groundTruthPub.topicName =
                TrackPublishedTopic(robotObject.name, entityNamespace, groundTruthPub.topicName);
            groundTruthPub.tfTopicName =
                TrackPublishedTopic(robotObject.name, entityNamespace, groundTruthPub.tfTopicName);
        }

        string directoryPath = Path.GetDirectoryName(filePath);
        int assetsIndex = directoryPath.IndexOf("Assets");
        if (assetsIndex >= 0)
        {
            directoryPath = directoryPath.Substring(assetsIndex);
        }
        XmlNode robotNode = xmlDoc.SelectSingleNode("/robot");

        // <collision_material> の適用。URDF Importer はこの要素を知らないので
        // インポート後にこちらで当てる (実装とテストは UrdfProperties アセンブリ)。
        CollisionMaterialApplier.Apply(robotObject, robotNode);

        // sensor_only (トリガ) しか持たないエンティティは何にも支えられない。ルートが
        // immovable (world リンク) でなければ床を抜けて落ち続けるので、黙って落とさず警告する。
        // 雑草のような静的な物体は world リンクに fixed で吊るのが正しい書き方。
        if (CollisionMaterialApplier.AllCollidersAreSensorOnly(robotObject))
        {
            ArticulationBody sensorOnlyRoot = GetEntityRootBody(robotObject);
            if (sensorOnlyRoot != null && !sensorOnlyRoot.immovable && sensorOnlyRoot.useGravity)
            {
                Debug.LogWarning(
                    $"[CollisionMaterial] entity '{robotObject.name}' has only sensor_only (trigger) " +
                    "colliders and a movable root; it will fall through the floor. " +
                    "Attach it to a 'world' link with a fixed joint to keep it in place.");
            }
        }

        // サーボモデル (摩擦・バックラッシ) の設定: <servo_model joint="..."> 要素
        if (robotNode != null)
        {
            ServoJointModel[] servoModels = new ServoJointModel[articulationBodyList.Count];
            bool anyServoModel = false;
            XmlNodeList servoModelNodes = robotNode.SelectNodes("servo_model");
            foreach (XmlNode servoNode in servoModelNodes)
            {
                string servoJointName = servoNode.Attributes["joint"]?.Value;
                int jointIndex = jointNameList.IndexOf(servoJointName);
                if (jointIndex < 0)
                {
                    Debug.LogWarning($"[ServoModel] joint '{servoJointName}' not found, skipping");
                    continue;
                }
                if (anyEffortJoint && effortModes[jointIndex])
                {
                    // サーボモデルは位置制御のモデルなので effort 指令とは両立しない。
                    // ros2_control の宣言 (明示) を優先する。
                    Debug.LogWarning($"[ServoModel] joint '{servoJointName}' uses the effort command interface; ignoring its <servo_model>");
                    continue;
                }
                ArticulationBody jointBody = articulationBodyList[jointIndex];
                ServoJointModel model = jointBody.gameObject.AddComponent<ServoJointModel>();

                // xDrive の stiffness/damping は SI (N·m/rad) のままモデルに流用できる
                // (target のみ度単位だが、剛性はラジアン換算誤差に掛かる)
                ArticulationDrive jointDrive = jointBody.xDrive;
                model.servoStiffness = jointDrive.stiffness;
                model.servoDamping = jointDrive.damping;
                if (jointDrive.forceLimit < float.MaxValue)
                    model.motorTorqueLimit = jointDrive.forceLimit;

                XmlNode servoFrictionNode = servoNode.SelectSingleNode("friction");
                if (servoFrictionNode != null)
                {
                    model.staticFriction = TryParseFloat(servoFrictionNode.Attributes["static"]?.Value);
                    model.dynamicFriction = TryParseFloat(servoFrictionNode.Attributes["dynamic"]?.Value);
                    model.stribeckVelocity = TryParseFloat(servoFrictionNode.Attributes["stribeck_velocity"]?.Value, 0.1f);
                    model.viscousFriction = TryParseFloat(servoFrictionNode.Attributes["viscous"]?.Value);
                }
                XmlNode backlashNode = servoNode.SelectSingleNode("backlash");
                if (backlashNode != null)
                {
                    model.backlashWidth = TryParseFloat(backlashNode.Attributes["width"]?.Value);
                    // Same default as ServoJointModel: 400 N*m/rad is past the
                    // point where the dead-zone term stays quantitative at
                    // 50 Hz, so a URDF that omits the attribute would silently
                    // get a transmission the model cannot resolve.
                    model.transmissionStiffness = TryParseFloat(backlashNode.Attributes["stiffness"]?.Value, 20f);
                    model.transmissionDamping = TryParseFloat(backlashNode.Attributes["damping"]?.Value, 0.5f);
                }
                XmlNode motorNode = servoNode.SelectSingleNode("motor");
                if (motorNode != null)
                {
                    model.motorInertia = TryParseFloat(motorNode.Attributes["inertia"]?.Value, 2e-3f);
                    if (motorNode.Attributes["p_gain"] != null)
                        model.servoStiffness = TryParseFloat(motorNode.Attributes["p_gain"].Value);
                    if (motorNode.Attributes["d_gain"] != null)
                        model.servoDamping = TryParseFloat(motorNode.Attributes["d_gain"].Value);
                    if (motorNode.Attributes["torque_limit"] != null)
                        model.motorTorqueLimit = TryParseFloat(motorNode.Attributes["torque_limit"].Value);
                }
                servoModels[jointIndex] = model;
                anyServoModel = true;
                Debug.Log($"[ServoModel] joint '{servoJointName}': friction(static={model.staticFriction}, dynamic={model.dynamicFriction}), backlash(width={model.backlashWidth}, K={model.transmissionStiffness}), servo(P={model.servoStiffness}, D={model.servoDamping})");
            }
            if (anyServoModel)
            {
                jointStateSub.servoModels = servoModels;
            }
        }

        // Buoyancy Material の収集と ArticulationFloatingObject/HydrodynamicFloatingObject の付与
        Dictionary<string, BuoyancySpec> buoyancyMaterialDict = new Dictionary<string, BuoyancySpec>();
        bool useHydrodynamics = false; // URDFでuse_hydrodynamics="true"が指定されているか
        HydrodynamicParameters hydrodynamicParams = null;

        if (robotNode != null)
        {
            XmlNodeList buoyancyMaterials = robotNode.SelectNodes("buoyancy_material");
            foreach (XmlNode buoyancyMaterial in buoyancyMaterials)
            {
                string materialName = buoyancyMaterial.Attributes["name"]?.Value;
                var spec = new BuoyancySpec { density = 1.0f };
                XmlNode densityNode = buoyancyMaterial.SelectSingleNode("density");
                if (densityNode != null)
                {
                    spec.density = TryParseFloat(densityNode.Attributes["value"]?.Value, 1.0f);
                }
                // <volume value="0.12"/> で排水体積 [m^3] を明示、value="auto" で
                // コライダ形状から計算。無指定なら従来どおり density (比重) から
                // V = m / (1000 * density)。
                ParseBuoyancyVolume(buoyancyMaterial.SelectSingleNode("volume"), ref spec);
                if (!string.IsNullOrEmpty(materialName))
                {
                    buoyancyMaterialDict[materialName] = spec;
                }
            }

            // hydrodynamics要素をチェック (MARUS連携の水力学モデル) - ロボット全体のデフォルトパラメータ
            XmlNode defaultHydrodynamicsNode = robotNode.SelectSingleNode("hydrodynamics");
            if (defaultHydrodynamicsNode != null)
            {
                useHydrodynamics = true;
                hydrodynamicParams = ParseHydrodynamicsNode(defaultHydrodynamicsNode, null);
                Debug.Log($"[Hydrodynamics] Default params loaded: water_density={hydrodynamicParams.waterDensity}");
            }
        }

        // URDF が水関係の要素 (buoyancy_material / hydrodynamics) を一つでも
        // 宣言している場合に限り、全リンクに ArticulationFloatingObject または
        // HydrodynamicFloatingObject を付与する。
        //
        // 無条件に付与してはいけない: 両コンポーネントとも
        // [RequireComponent(typeof(ArticulationBody))] を持つため、衝突ジオメトリ
        // の子 GameObject (Collisions/…) に AddComponent した瞬間、そこへ質量
        // 1 kg (Unity 既定値) の ArticulationBody が暗黙に生成される。この入れ子
        // ボディは既定で FixedJoint としてリンクに剛結され、衝突ジオメトリ
        // 1 個につき約 1 kg の見えない質量がロボットに加算されていた
        // (例: 質量 1 kg の単一リンクで接地反力が 19.6 N = 2 倍になる)。
        // 水要素を持たないロボットには余分なボディを一切作らない。
        bool robotDeclaresWaterFeatures =
            buoyancyMaterialDict.Count > 0 ||
            useHydrodynamics ||
            (robotNode != null &&
             (robotNode.SelectSingleNode("link/collision/buoyancy_material") != null ||
              robotNode.SelectSingleNode("link/collision/hydrodynamics") != null));

        if (robotNode != null && robotDeclaresWaterFeatures)
        {
            XmlNodeList links = robotNode.SelectNodes("link");
            foreach (XmlNode link in links)
            {
                string linkName = link.Attributes["name"]?.Value;
                GameObject targetObject = FindInChildrenByName(robotObject.transform, linkName);
                if (targetObject != null)
                {
                    ArticulationBody artBody = targetObject.GetComponent<ArticulationBody>();
                    Collider linkCollider = targetObject.GetComponentInChildren<Collider>();

                    if (artBody != null && linkCollider != null)
                    {
                        // Colliderがあるオブジェクトを探す
                        GameObject colliderObject = linkCollider.gameObject;

                        // ArticulationBodyがあるか確認、なければ親から取得
                        ArticulationBody targetArtBody = colliderObject.GetComponent<ArticulationBody>();
                        if (targetArtBody == null)
                        {
                            targetArtBody = colliderObject.GetComponentInParent<ArticulationBody>();
                        }

                        if (targetArtBody != null)
                        {
                            // デフォルトは比重 1.0 (= 中性浮力)
                            var spec = new BuoyancySpec { density = 1.0f };

                            // buoyancy_materialが指定されていれば、その密度/体積を使用
                            XmlNode collisionNode = link.SelectSingleNode("collision");
                            if (collisionNode != null)
                            {
                                XmlNode buoyancyMaterialNode = collisionNode.SelectSingleNode("buoyancy_material");
                                if (buoyancyMaterialNode != null)
                                {
                                    string materialName = buoyancyMaterialNode.Attributes["name"]?.Value;
                                    if (!string.IsNullOrEmpty(materialName) && buoyancyMaterialDict.ContainsKey(materialName))
                                    {
                                        spec = buoyancyMaterialDict[materialName];
                                    }
                                    // 参照側の <volume> はマテリアル定義を上書きする
                                    ParseBuoyancyVolume(buoyancyMaterialNode.SelectSingleNode("volume"), ref spec);
                                }
                            }
                            float density = spec.density;

                            // リンク固有のhydrodynamicsパラメータをチェック
                            XmlNode linkHydrodynamicsNode = collisionNode?.SelectSingleNode("hydrodynamics");
                            bool linkHasHydrodynamics = linkHydrodynamicsNode != null;

                            if (useHydrodynamics || linkHasHydrodynamics)
                            {
                                // HydrodynamicFloatingObjectを追加 (MARUS水力学モデル)。
                                // 複合コライダのトリガーコールバックはボディ側の
                                // GameObject に届くので、リンク本体へ付ける。
                                GameObject bodyObject = targetArtBody.gameObject;
                                HydrodynamicFloatingObject hydroObj = bodyObject.GetComponent<HydrodynamicFloatingObject>();
                                if (hydroObj == null)
                                {
                                    hydroObj = bodyObject.AddComponent<HydrodynamicFloatingObject>();
                                }
                                hydroObj.Density = density;
                                if (spec.fromGeometry)
                                {
                                    hydroObj.VolumeMode = NaughtyWaterBuoyancy.BuoyancyVolumeMode.FromGeometry;
                                }
                                else if (spec.hasVolume)
                                {
                                    hydroObj.VolumeMode = NaughtyWaterBuoyancy.BuoyancyVolumeMode.Explicit;
                                    hydroObj.ExplicitVolume = spec.volume;
                                }

                                // リンク固有のパラメータがあれば、デフォルトを上書きしてマージ
                                if (linkHasHydrodynamics)
                                {
                                    HydrodynamicParameters linkParams = ParseHydrodynamicsNode(linkHydrodynamicsNode, hydrodynamicParams);
                                    hydroObj.Parameters = linkParams;
                                    Debug.Log($"Added HydrodynamicFloatingObject to {linkName} with density {density} (link-specific params)");
                                }
                                else if (hydrodynamicParams != null)
                                {
                                    hydroObj.Parameters = hydrodynamicParams;
                                    Debug.Log($"Added HydrodynamicFloatingObject to {linkName} with density {density} (default params)");
                                }
                                else
                                {
                                    Debug.Log($"Added HydrodynamicFloatingObject to {linkName} with density {density} (built-in defaults)");
                                }
                            }
                            else
                            {
                                // ArticulationFloatingObjectを追加 (従来の浮力のみ)。
                                // 取り付け先はリンク本体 (上記と同じ理由)。
                                GameObject bodyObject = targetArtBody.gameObject;
                                ArticulationFloatingObject floatingObj = bodyObject.GetComponent<ArticulationFloatingObject>();
                                if (floatingObj == null)
                                {
                                    floatingObj = bodyObject.AddComponent<ArticulationFloatingObject>();
                                }
                                floatingObj.Density = density;
                                if (spec.fromGeometry)
                                {
                                    floatingObj.VolumeMode = NaughtyWaterBuoyancy.BuoyancyVolumeMode.FromGeometry;
                                }
                                else if (spec.hasVolume)
                                {
                                    floatingObj.VolumeMode = NaughtyWaterBuoyancy.BuoyancyVolumeMode.Explicit;
                                    floatingObj.ExplicitVolume = spec.volume;
                                }
                                Debug.Log($"Added ArticulationFloatingObject to {linkName} with density {density}");
                            }
                        }
                    }
                }
            }
        }

        // Aerodynamics 設定（空力学モデル）
        AeroSurfaceParameters defaultAeroParams = null;
        bool useAerodynamics = false;

        if (robotNode != null)
        {
            // ロボット全体のデフォルト空力学パラメータを読み込む
            XmlNode defaultAerodynamicsNode = robotNode.SelectSingleNode("aerodynamics");
            if (defaultAerodynamicsNode != null)
            {
                useAerodynamics = true;
                defaultAeroParams = ParseAerodynamicsNode(defaultAerodynamicsNode, null);
                Debug.Log($"[Aerodynamics] Default params loaded: liftSlope={defaultAeroParams.liftSlope}, chord={defaultAeroParams.chord}");
            }

            // リンクごとの空力学サーフェスを設定
            XmlNodeList links = robotNode.SelectNodes("link");
            foreach (XmlNode link in links)
            {
                string linkName = link.Attributes["name"]?.Value;
                GameObject targetObject = FindInChildrenByName(robotObject.transform, linkName);
                if (targetObject == null) continue;

                XmlNode collisionNode = link.SelectSingleNode("collision");
                if (collisionNode == null) continue;

                // aerodynamic_surface 要素を検索
                XmlNode aeroSurfaceNode = collisionNode.SelectSingleNode("aerodynamic_surface");
                if (aeroSurfaceNode == null && !useAerodynamics) continue;

                // 明示的な aerodynamic_surface 要素がある場合のみサーフェスを追加
                if (aeroSurfaceNode != null)
                {
                    // Colliderオブジェクトを取得
                    Collider linkCollider = targetObject.GetComponentInChildren<Collider>();
                    GameObject surfaceObject = linkCollider != null ? linkCollider.gameObject : targetObject;

                    // AeroSurface コンポーネントを追加
                    AeroSurface aeroSurface = surfaceObject.GetComponent<AeroSurface>();
                    if (aeroSurface == null)
                    {
                        aeroSurface = surfaceObject.AddComponent<AeroSurface>();
                    }

                    // パラメータを解析して設定
                    AeroSurfaceParameters surfaceParams = ParseAerodynamicsNode(aeroSurfaceNode, defaultAeroParams);
                    SetAeroSurfaceParameters(aeroSurface, surfaceParams);

                    // 制御面設定
                    XmlNode controlNode = aeroSurfaceNode.SelectSingleNode("control_surface");
                    if (controlNode != null)
                    {
                        SetAeroSurfaceControlSettings(aeroSurface, controlNode);
                    }

                    Debug.Log($"[Aerodynamics] Added AeroSurface to {linkName}: chord={surfaceParams.chord}, span={surfaceParams.span}, liftSlope={surfaceParams.liftSlope}");
                }
            }

            // AerodynamicsController をルートオブジェクトに追加（空力サーフェスがある場合のみ）
            AeroSurface[] allSurfaces = robotObject.GetComponentsInChildren<AeroSurface>();
            if (allSurfaces.Length > 0)
            {
                AerodynamicsController aeroController = robotObject.GetComponent<AerodynamicsController>();
                if (aeroController == null)
                {
                    aeroController = robotObject.AddComponent<AerodynamicsController>();
                }

                // デフォルトの流体密度を設定
                if (defaultAeroParams != null)
                {
                    aeroController.FluidDensity = defaultAeroParams.fluidDensity;
                }

                Debug.Log($"[Aerodynamics] Added AerodynamicsController with {allSurfaces.Length} surfaces");
            }
        }

        // センサ設定 (URDF 内の <simulation> 要素に基づく)
        int next_display_number = 1;
        if (robotNode != null)
        {
            XmlNode simulationNode = robotNode.SelectSingleNode("simulation");
            if (simulationNode == null)
            {
                Debug.LogWarning("<unity> is deprecated. Use <simulation> instead.");
                simulationNode = robotNode.SelectSingleNode("unity");
            }
            if (simulationNode != null)
            {
                XmlNodeList unitySensors = simulationNode.SelectNodes("sensor");
                foreach (XmlNode sensor in unitySensors)
                {
                    string sensorType = sensor.Attributes["type"]?.Value;
                    string sensorLinkName = sensor.Attributes["name"]?.Value;
                    GameObject targetObject = FindInChildrenByName(robotObject.transform, sensorLinkName);
                    if (targetObject != null)
                    {
                        switch (sensorType)
                        {
                            case "lidar":
                                Debug.Log("sensor type 'lidar' found");
                                // ランタイムで利用可能な LiDAR コンポーネントの追加処理を記述
                                RaycastLiDARSensor lidarSensor = targetObject.AddComponent<RaycastLiDARSensor>();

                                float lidarMinRange = TryParseFloat(sensor.SelectSingleNode("ray/range/min").InnerText);
                                float lidarMaxRange = TryParseFloat(sensor.SelectSingleNode("ray/range/max").InnerText);
                                float lidarGaussianNoiseSigma = TryParseFloat(sensor.SelectSingleNode("ray/noise/stddev").InnerText);

                                if (sensor.SelectSingleNode("ray/scan/vertical") == null)
                                {
                                    int pointsNumPerScan = int.Parse(sensor.SelectSingleNode("ray/scan/horizontal/samples").InnerText);
                                    var scanPattern = ScriptableObject.CreateInstance<ScanPattern>();
                                    scanPattern.size = pointsNumPerScan;
                                    scanPattern.scans = new Unity.Mathematics.float3[scanPattern.size];
                                    scanPattern.minZenithAngle = Mathf.PI / 2.0f;
                                    scanPattern.maxZenithAngle = Mathf.PI / 2.0f;
                                    scanPattern.minAzimuthAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/horizontal/min_angle").InnerText);
                                    scanPattern.maxAzimuthAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/horizontal/max_angle").InnerText);
                                    float angleStep = (scanPattern.maxAzimuthAngle - scanPattern.minAzimuthAngle) / (scanPattern.size - 1);
                                    for (int i = 0; i < scanPattern.size; i++)
                                    {
                                        float azimuth = scanPattern.minAzimuthAngle + i * angleStep;
                                        // 水平面上のスキャン方向を設定 (zenithは90度固定)
                                        scanPattern.scans[i] = new Unity.Mathematics.float3(
                                            -Mathf.Sin(azimuth),
                                            0.0f,  // 水平面なのでY=0
                                            Mathf.Cos(azimuth)
                                        );
                                    }
                                    // Use public Configure API instead of Reflection
                                    lidarSensor.Configure(scanPattern, lidarMinRange, lidarMaxRange, lidarGaussianNoiseSigma, pointsNumPerScan);
                                    lidarSensor.Initialize();

                                    // Set update rate from URDF AFTER Initialize()
                                    var lidarUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                    if (lidarUpdateRateNode != null)
                                    {
                                        float updateRate = TryParseFloat(lidarUpdateRateNode.InnerText);
                                        SetSensorUpdateRate(lidarSensor, updateRate, "LiDAR:" + sensorLinkName);
                                    }

                                    LaserScanMsgPublisher laserScanMsgPublisher = targetObject.AddComponent<LaserScanMsgPublisher>();
                                    // Set publisher update rate to match sensor
                                    if (lidarUpdateRateNode != null)
                                    {
                                        float updateRate = TryParseFloat(lidarUpdateRateNode.InnerText);
                                        SetPublisherUpdateRate(laserScanMsgPublisher, updateRate, "LaserScan:" + sensorLinkName);
                                    }
                                    // Use public API instead of Reflection
                                    var laserScanMsgPublisherSerializer = new LaserScanMsgSerializer();
                                    laserScanMsgPublisherSerializer.SetSource(lidarSensor);
                                    var laserScanHeader = new HeaderSerializer();
                                    laserScanHeader.Configure(lidarSensor, sensorLinkName);
                                    laserScanMsgPublisherSerializer.Configure(laserScanHeader, scanPattern, lidarMinRange, lidarMaxRange, lidarGaussianNoiseSigma);
                                    laserScanMsgPublisher.serializer = laserScanMsgPublisherSerializer;
                                    laserScanMsgPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/scan");
                                }
                                else
                                {
                                    int verticalSamples = int.Parse(sensor.SelectSingleNode("ray/scan/vertical/samples").InnerText);
                                    int horizontalSamples = int.Parse(sensor.SelectSingleNode("ray/scan/horizontal/samples").InnerText);
                                    int pointsNumPerScan3D = horizontalSamples * verticalSamples;
                                    var scanPattern = ScriptableObject.CreateInstance<ScanPattern>();
                                    scanPattern.size = pointsNumPerScan3D;
                                    scanPattern.scans = new Unity.Mathematics.float3[scanPattern.size];
                                    scanPattern.minZenithAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/vertical/min_angle").InnerText);
                                    scanPattern.maxZenithAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/vertical/max_angle").InnerText);
                                    scanPattern.minAzimuthAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/horizontal/min_angle").InnerText);
                                    scanPattern.maxAzimuthAngle = TryParseFloat(sensor.SelectSingleNode("ray/scan/horizontal/max_angle").InnerText);
                                    float verticalAngleStep = (scanPattern.maxZenithAngle - scanPattern.minZenithAngle) / (verticalSamples - 1);
                                    float horizontalAngleStep = (scanPattern.maxAzimuthAngle - scanPattern.minAzimuthAngle) / (horizontalSamples - 1);
                                    for (int i = 0; i < horizontalSamples; i++)
                                    {
                                        float azimuth = scanPattern.minAzimuthAngle + i * horizontalAngleStep;
                                        for (int j = 0; j < verticalSamples; j++)
                                        {
                                            float zenith = scanPattern.minZenithAngle + i * verticalAngleStep;

                                            scanPattern.scans[i * verticalSamples + j] = new Unity.Mathematics.float3(
                                                Mathf.Cos(zenith) * -Mathf.Sin(azimuth),
                                                Mathf.Sin(zenith),
                                                Mathf.Cos(zenith) * Mathf.Cos(azimuth)
                                            );
                                        }
                                    }
                                    // Use public Configure API instead of Reflection
                                    lidarSensor.Configure(scanPattern, lidarMinRange, lidarMaxRange, lidarGaussianNoiseSigma, pointsNumPerScan3D);
                                    lidarSensor.Initialize();

                                    // Set update rate from URDF AFTER Initialize()
                                    var lidar3DUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                    if (lidar3DUpdateRateNode != null)
                                    {
                                        float updateRate = TryParseFloat(lidar3DUpdateRateNode.InnerText);
                                        SetSensorUpdateRate(lidarSensor, updateRate, "LiDAR3D:" + sensorLinkName);
                                    }

                                    LiDARPointCloud2MsgPublisher lidarPointCloud2MsgPublisher = targetObject.AddComponent<LiDARPointCloud2MsgPublisher>();
                                    // Set publisher update rate to match sensor
                                    if (lidar3DUpdateRateNode != null)
                                    {
                                        float updateRate = TryParseFloat(lidar3DUpdateRateNode.InnerText);
                                        SetPublisherUpdateRate(lidarPointCloud2MsgPublisher, updateRate, "LiDARPointCloud2:" + sensorLinkName);
                                    }
                                    // Use public API instead of Reflection
                                    var lidarPointCloud2MsgPublisherSerializer = new PointCloud2MsgSerializer<UnitySensors.DataType.Sensor.PointCloud.PointXYZI>();
                                    lidarPointCloud2MsgPublisherSerializer.SetSource(lidarSensor);
                                    var pointCloud2Header = new HeaderSerializer();
                                    pointCloud2Header.Configure(lidarSensor, sensorLinkName);
                                    lidarPointCloud2MsgPublisherSerializer.Configure(pointCloud2Header);
                                    lidarPointCloud2MsgPublisher.serializer = lidarPointCloud2MsgPublisherSerializer;
                                    lidarPointCloud2MsgPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/scan");
                                }
                                break;
                            case "camera":
                                Debug.Log("sensor type 'camera' found");
                                if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
                                {
                                    // -nographics ではレンダリングできないので、描画依存のセンサは作らない
                                    // (深度カメラと LiDAR はレイキャスト実装なのでヘッドレスでも動く)
                                    Debug.LogWarning("sensor 'camera' on " + sensorLinkName + " requires rendering; skipped under -nographics (headless). Use depth_camera or lidar instead.");
                                    break;
                                }
                                                                RGBCameraSensor cameraSensor = targetObject.AddComponent<RGBCameraSensor>();
                                float cameraFov = TryParseFloat(sensor.SelectSingleNode("horizontal_fov").InnerText) * 180.0f / 3.14f;
                                int image_width, image_height;
                                int.TryParse(sensor.SelectSingleNode("image/width").InnerText, out image_width);
                                int.TryParse(sensor.SelectSingleNode("image/height").InnerText, out image_height);
                                // Use public Configure API instead of Reflection
                                cameraSensor.Configure(new Vector2Int(image_width, image_height), cameraFov);
                                cameraSensor.Initialize(); // Awake は Configure 前に走るので再初期化して URDF の設定を反映
                                // Set update rate from URDF
                                var updateRateNode = sensor.SelectSingleNode("update_rate");
                                if (updateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(updateRateNode.InnerText);
                                    SetSensorUpdateRate(cameraSensor, updateRate, "Camera:" + sensorLinkName);
                                }
                                UnityEngine.Camera cameraComponent = targetObject.GetComponent<UnityEngine.Camera>();
                                if (cameraComponent != null)
                                {
                                    cameraComponent.targetDisplay = next_display_number;
                                    SensorVisualization.ExcludeFromCamera(cameraComponent);
                                    next_display_number++;
                                }
                                CameraInfoMsgPublisher cameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                float cameraUpdateRate = updateRateNode != null
                                    ? TryParseFloat(updateRateNode.InnerText) : 0.0f;
                                if (updateRateNode != null)
                                {
                                    SetPublisherUpdateRate(cameraInfoPublisher, cameraUpdateRate, "CameraInfo:" + sensorLinkName);
                                }
                                // Use public API instead of Reflection
                                var cameraInfoHeader = new HeaderSerializer();
                                cameraInfoHeader.Configure(cameraSensor, sensorLinkName);
                                var cameraInfoSerializer = new CameraInfoMsgSerializer();
                                cameraInfoSerializer.Configure(cameraSensor, cameraInfoHeader);
                                cameraInfoPublisher.serializer = cameraInfoSerializer;
                                cameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/camera_info");

                                // 画像は生と JPEG のどちらか。既定は生 (従来どおり)。
                                // 生画像は 720p で 1 枚 2.76 MB あり、ros_tcp_endpoint への
                                // 1 本の TCP がこれで詰まる。台数を積む構成では jpeg を選ぶ。
                                var cameraImageHeader = new HeaderSerializer();
                                cameraImageHeader.Configure(cameraSensor, sensorLinkName);
                                string cameraFormat = TryParseTextNode(sensor.SelectSingleNode("image/format"), "raw");
                                if (cameraFormat == "jpeg")
                                {
                                    int jpegQuality = Mathf.Clamp(
                                        TryParseIntNode(sensor.SelectSingleNode("image/quality"), 75), 1, 100);
                                    CompressedImageMsgPublisher cameraJpegPublisher = targetObject.AddComponent<CompressedImageMsgPublisher>();
                                    if (updateRateNode != null)
                                    {
                                        SetPublisherUpdateRate(cameraJpegPublisher, cameraUpdateRate, "CameraJpeg:" + sensorLinkName);
                                    }
                                    var cameraJpegSerializer = new CompressedImageMsgSerializer();
                                    cameraJpegSerializer.Configure(cameraSensor, cameraImageHeader, 0, jpegQuality); // Texture0
                                    cameraJpegPublisher.serializer = cameraJpegSerializer;
                                    // image_transport の慣習に合わせて <生画像のトピック>/compressed
                                    cameraJpegPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/image_raw/compressed");
                                    Debug.Log($"Camera {sensorLinkName} publishes JPEG (quality {jpegQuality})");
                                }
                                else
                                {
                                    if (cameraFormat != "raw")
                                    {
                                        Debug.LogWarning($"Unknown image format '{cameraFormat}'; using raw");
                                    }
                                    ImageMsgPublisher cameraImagePublisher = targetObject.AddComponent<ImageMsgPublisher>();
                                    if (updateRateNode != null)
                                    {
                                        SetPublisherUpdateRate(cameraImagePublisher, cameraUpdateRate, "CameraImage:" + sensorLinkName);
                                    }
                                    var cameraImageSerializer = new ImageMsgSerializer();
                                    cameraImageSerializer.Configure(cameraSensor, cameraImageHeader, 0, 0); // Texture0, RGB8
                                    cameraImagePublisher.serializer = cameraImageSerializer;
                                    cameraImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/image_raw");
                                }
                                break;
                            case "wideanglecamera":
                                Debug.Log("sensor type 'wideanglecamera' found");
                                if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
                                {
                                    // -nographics ではレンダリングできないので、描画依存のセンサは作らない
                                    // (深度カメラと LiDAR はレイキャスト実装なのでヘッドレスでも動く)
                                    Debug.LogWarning("sensor 'wideanglecamera' on " + sensorLinkName + " requires rendering; skipped under -nographics (headless). Use depth_camera or lidar instead.");
                                    break;
                                }
                                                                FisheyeCameraSensor fisheyeCameraSensor = targetObject.AddComponent<FisheyeCameraSensor>();
                                float fisheyeFov = TryParseFloat(sensor.SelectSingleNode("horizontal_fov").InnerText) * 180.0f / 3.14f;
                                int fisheye_image_width, fisheye_image_height;
                                int.TryParse(sensor.SelectSingleNode("image/width").InnerText, out fisheye_image_width);
                                int.TryParse(sensor.SelectSingleNode("image/height").InnerText, out fisheye_image_height);
                                // Use public Configure API instead of Reflection
                                fisheyeCameraSensor.Configure(new Vector2Int(fisheye_image_width, fisheye_image_height), fisheyeFov);
                                fisheyeCameraSensor.Initialize();
                                // Set update rate from URDF
                                var fisheyeUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (fisheyeUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(fisheyeUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(fisheyeCameraSensor, updateRate, "FisheyeCamera:" + sensorLinkName);
                                }
                                UnityEngine.Camera fisheyeCameraComponent = targetObject.GetComponent<UnityEngine.Camera>();
                                if (fisheyeCameraComponent != null)
                                {
                                    fisheyeCameraComponent.targetDisplay = next_display_number;
                                    SensorVisualization.ExcludeFromCamera(fisheyeCameraComponent);
                                    next_display_number++;
                                }
                                CameraInfoMsgPublisher fisheyeCameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                ImageMsgPublisher fisheyeCameraImagePublisher = targetObject.AddComponent<ImageMsgPublisher>();
                                // Set publisher update rate to match sensor
                                if (fisheyeUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(fisheyeUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(fisheyeCameraInfoPublisher, updateRate, "FisheyeCameraInfo:" + sensorLinkName);
                                    SetPublisherUpdateRate(fisheyeCameraImagePublisher, updateRate, "FisheyeCameraImage:" + sensorLinkName);
                                }
                                // Use public API instead of Reflection
                                var fisheyeCameraInfoHeader = new HeaderSerializer();
                                fisheyeCameraInfoHeader.Configure(fisheyeCameraSensor, sensorLinkName);
                                var fisheyeCameraInfoSerializer = new CameraInfoMsgSerializer();
                                fisheyeCameraInfoSerializer.Configure(fisheyeCameraSensor, fisheyeCameraInfoHeader);
                                fisheyeCameraInfoPublisher.serializer = fisheyeCameraInfoSerializer;
                                fisheyeCameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/fisheye_camera_info");

                                var fisheyeCameraImageHeader = new HeaderSerializer();
                                fisheyeCameraImageHeader.Configure(fisheyeCameraSensor, sensorLinkName);
                                var fisheyeCameraImageSerializer = new ImageMsgSerializer();
                                fisheyeCameraImageSerializer.Configure(fisheyeCameraSensor, fisheyeCameraImageHeader, 0, 0); // Texture0, RGB8
                                fisheyeCameraImagePublisher.serializer = fisheyeCameraImageSerializer;
                                fisheyeCameraImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/fisheye_image_raw");
                                break;
                            case "panoramiccamera":
                                Debug.Log("sensor type 'panoramiccamera' found");
                                if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
                                {
                                    // -nographics ではレンダリングできないので、描画依存のセンサは作らない
                                    // (深度カメラと LiDAR はレイキャスト実装なのでヘッドレスでも動く)
                                    Debug.LogWarning("sensor 'panoramiccamera' on " + sensorLinkName + " requires rendering; skipped under -nographics (headless). Use depth_camera or lidar instead.");
                                    break;
                                }
                                                                PanoramicCameraSensor panoramicCameraSensor = targetObject.AddComponent<PanoramicCameraSensor>();
                                float panoramicFov = TryParseFloat(sensor.SelectSingleNode("horizontal_fov").InnerText) * 180.0f / 3.14f;
                                int panoramic_image_width, panoramic_image_height;
                                int.TryParse(sensor.SelectSingleNode("image/width").InnerText, out panoramic_image_width);
                                int.TryParse(sensor.SelectSingleNode("image/height").InnerText, out panoramic_image_height);
                                // Use public Configure API instead of Reflection
                                panoramicCameraSensor.Configure(new Vector2Int(panoramic_image_width, panoramic_image_height), panoramicFov);
                                panoramicCameraSensor.Initialize();
                                // Set update rate from URDF
                                var panoramicUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (panoramicUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(panoramicUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(panoramicCameraSensor, updateRate, "PanoramicCamera:" + sensorLinkName);
                                }
                                UnityEngine.Camera panoramicCameraComponent = targetObject.GetComponent<UnityEngine.Camera>();
                                if (panoramicCameraComponent != null)
                                {
                                    panoramicCameraComponent.targetDisplay = next_display_number;
                                    SensorVisualization.ExcludeFromCamera(panoramicCameraComponent);
                                    next_display_number++;
                                }
                                CameraInfoMsgPublisher panoramicCameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                CompressedImageMsgPublisher panoramicCameraImagePublisher = targetObject.AddComponent<CompressedImageMsgPublisher>();
                                // Set publisher update rate to match sensor
                                if (panoramicUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(panoramicUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(panoramicCameraInfoPublisher, updateRate, "PanoramicCameraInfo:" + sensorLinkName);
                                    SetPublisherUpdateRate(panoramicCameraImagePublisher, updateRate, "PanoramicCameraImage:" + sensorLinkName);
                                }
                                // Use public API instead of Reflection
                                var panoramicCameraInfoHeader = new HeaderSerializer();
                                panoramicCameraInfoHeader.Configure(panoramicCameraSensor, sensorLinkName);
                                var panoramicCameraInfoSerializer = new CameraInfoMsgSerializer();
                                panoramicCameraInfoSerializer.Configure(panoramicCameraSensor, panoramicCameraInfoHeader);
                                panoramicCameraInfoPublisher.serializer = panoramicCameraInfoSerializer;
                                panoramicCameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/panoramic_camera_info");

                                var panoramicCameraImageHeader = new HeaderSerializer();
                                panoramicCameraImageHeader.Configure(panoramicCameraSensor, sensorLinkName);
                                var panoramicCameraImageSerializer = new CompressedImageMsgSerializer();
                                panoramicCameraImageSerializer.Configure(panoramicCameraSensor, panoramicCameraImageHeader, 0); // Texture0
                                panoramicCameraImagePublisher.serializer = panoramicCameraImageSerializer;
                                panoramicCameraImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/panoramic_image_raw");
                                break;
                            case "depth_camera":
                                Debug.Log("sensor type 'depth_camera' found");
                                DepthCameraSensor depthCameraSensor = targetObject.AddComponent<DepthCameraSensor>();
                                float depthFov = TryParseFloat(sensor.SelectSingleNode("horizontal_fov").InnerText) * 180.0f / 3.14f;
                                int depth_image_width, depth_image_height;
                                int.TryParse(sensor.SelectSingleNode("image/width").InnerText, out depth_image_width);
                                int.TryParse(sensor.SelectSingleNode("image/height").InnerText, out depth_image_height);
                                // Get min/max range for depth camera
                                var depthMinRangeNode = sensor.SelectSingleNode("clip/near");
                                var depthMaxRangeNode = sensor.SelectSingleNode("clip/far");
                                float depthMinRange = depthMinRangeNode != null ? TryParseFloat(depthMinRangeNode.InnerText) : 0.05f;
                                float depthMaxRange = depthMaxRangeNode != null ? TryParseFloat(depthMaxRangeNode.InnerText) : 100.0f;
                                // Use public Configure API instead of Reflection
                                depthCameraSensor.Configure(new Vector2Int(depth_image_width, depth_image_height), depthFov, depthMinRange, depthMaxRange);
                                depthCameraSensor.Initialize();

                                // Set update rate from URDF
                                var depthUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (depthUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(depthUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(depthCameraSensor, updateRate, "DepthCamera:" + sensorLinkName);
                                }
                                UnityEngine.Camera depthCameraComponent = targetObject.GetComponent<UnityEngine.Camera>();
                                if (depthCameraComponent != null)
                                {
                                    depthCameraComponent.targetDisplay = next_display_number;
                                    SensorVisualization.ExcludeFromCamera(depthCameraComponent);
                                    next_display_number++;
                                    Debug.Log("Depth camera component configured");
                                }
                                CameraInfoMsgPublisher depthCameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                ImageMsgPublisher depthCameraImagePublisher = targetObject.AddComponent<ImageMsgPublisher>();
                                // Set publisher update rate to match sensor
                                if (depthUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(depthUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(depthCameraInfoPublisher, updateRate, "DepthCameraInfo:" + sensorLinkName);
                                    SetPublisherUpdateRate(depthCameraImagePublisher, updateRate, "DepthCameraImage:" + sensorLinkName);
                                }
                                // Use public API instead of Reflection
                                var depthCameraInfoHeader = new HeaderSerializer();
                                depthCameraInfoHeader.Configure(depthCameraSensor, sensorLinkName);
                                var depthCameraInfoSerializer = new CameraInfoMsgSerializer();
                                depthCameraInfoSerializer.Configure(depthCameraSensor, depthCameraInfoHeader);
                                depthCameraInfoPublisher.serializer = depthCameraInfoSerializer;
                                depthCameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/depth_camera_info");

                                var depthCameraImageHeader = new HeaderSerializer();
                                depthCameraImageHeader.Configure(depthCameraSensor, sensorLinkName);
                                var depthCameraImageSerializer = new ImageMsgSerializer();
                                depthCameraImageSerializer.Configure(depthCameraSensor, depthCameraImageHeader, 0, 1); // Texture0, 32FC1
                                depthCameraImagePublisher.serializer = depthCameraImageSerializer;
                                depthCameraImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/depth_image_raw");
                                break;
                            case "rgbd_camera":
                                Debug.Log("sensor type 'rgbd_camera' found");
                                if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
                                {
                                    // -nographics ではレンダリングできないので、描画依存のセンサは作らない
                                    // (深度カメラと LiDAR はレイキャスト実装なのでヘッドレスでも動く)
                                    Debug.LogWarning("sensor 'rgbd_camera' on " + sensorLinkName + " requires rendering; skipped under -nographics (headless). Use depth_camera or lidar instead.");
                                    break;
                                }
                                                                RGBDCameraSensor rgbdCameraSensor = targetObject.AddComponent<RGBDCameraSensor>();
                                float rgbdFov = TryParseFloat(sensor.SelectSingleNode("horizontal_fov").InnerText) * 180.0f / 3.14f;
                                int rgbd_image_width, rgbd_image_height;
                                int.TryParse(sensor.SelectSingleNode("image/width").InnerText, out rgbd_image_width);
                                int.TryParse(sensor.SelectSingleNode("image/height").InnerText, out rgbd_image_height);
                                // Get min/max range for RGBD camera
                                var rgbdMinRangeNode = sensor.SelectSingleNode("clip/near");
                                var rgbdMaxRangeNode = sensor.SelectSingleNode("clip/far");
                                float rgbdMinRange = rgbdMinRangeNode != null ? TryParseFloat(rgbdMinRangeNode.InnerText) : 0.05f;
                                float rgbdMaxRange = rgbdMaxRangeNode != null ? TryParseFloat(rgbdMaxRangeNode.InnerText) : 100.0f;
                                // Use public Configure API instead of Reflection
                                rgbdCameraSensor.Configure(new Vector2Int(rgbd_image_width, rgbd_image_height), rgbdFov, rgbdMinRange, rgbdMaxRange);
                                rgbdCameraSensor.Initialize();

                                Debug.Log("RGBD camera component configured");

                                // Set update rate from URDF
                                var rgbdUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (rgbdUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(rgbdUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(rgbdCameraSensor, updateRate, "RGBDCamera:" + sensorLinkName);
                                }
                                UnityEngine.Camera rgbdCameraComponent = targetObject.GetComponent<UnityEngine.Camera>();
                                if (rgbdCameraComponent != null)
                                {
                                    rgbdCameraComponent.targetDisplay = next_display_number;
                                    SensorVisualization.ExcludeFromCamera(rgbdCameraComponent);
                                    next_display_number++;
                                }

                                // Setup publishers for both depth and color
                                CameraInfoMsgPublisher rgbdDepthCameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                ImageMsgPublisher rgbdDepthImagePublisher = targetObject.AddComponent<ImageMsgPublisher>();
                                CameraInfoMsgPublisher rgbdColorCameraInfoPublisher = targetObject.AddComponent<CameraInfoMsgPublisher>();
                                ImageMsgPublisher rgbdColorImagePublisher = targetObject.AddComponent<ImageMsgPublisher>();

                                // Set publisher update rates to match sensor
                                if (rgbdUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(rgbdUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(rgbdDepthCameraInfoPublisher, updateRate, "RGBDDepthCameraInfo:" + sensorLinkName);
                                    SetPublisherUpdateRate(rgbdDepthImagePublisher, updateRate, "RGBDDepthImage:" + sensorLinkName);
                                    SetPublisherUpdateRate(rgbdColorCameraInfoPublisher, updateRate, "RGBDColorCameraInfo:" + sensorLinkName);
                                    SetPublisherUpdateRate(rgbdColorImagePublisher, updateRate, "RGBDColorImage:" + sensorLinkName);
                                }

                                // Use public API instead of Reflection
                                // Configure depth camera info publisher
                                var rgbdDepthCameraInfoHeader = new HeaderSerializer();
                                rgbdDepthCameraInfoHeader.Configure(rgbdCameraSensor, sensorLinkName);
                                var rgbdDepthCameraInfoSerializer = new CameraInfoMsgSerializer();
                                rgbdDepthCameraInfoSerializer.Configure(rgbdCameraSensor, rgbdDepthCameraInfoHeader);
                                rgbdDepthCameraInfoPublisher.serializer = rgbdDepthCameraInfoSerializer;
                                rgbdDepthCameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/depth/camera_info");

                                // Configure depth image publisher
                                var rgbdDepthImageHeader = new HeaderSerializer();
                                rgbdDepthImageHeader.Configure(rgbdCameraSensor, sensorLinkName);
                                var rgbdDepthImageSerializer = new ImageMsgSerializer();
                                rgbdDepthImageSerializer.Configure(rgbdCameraSensor, rgbdDepthImageHeader, 0, 1); // Texture0 (depth), 32FC1
                                rgbdDepthImagePublisher.serializer = rgbdDepthImageSerializer;
                                rgbdDepthImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/depth/image_raw");

                                // Configure color camera info publisher
                                var rgbdColorCameraInfoHeader = new HeaderSerializer();
                                rgbdColorCameraInfoHeader.Configure(rgbdCameraSensor, sensorLinkName);
                                var rgbdColorCameraInfoSerializer = new CameraInfoMsgSerializer();
                                rgbdColorCameraInfoSerializer.Configure(rgbdCameraSensor, rgbdColorCameraInfoHeader);
                                rgbdColorCameraInfoPublisher.serializer = rgbdColorCameraInfoSerializer;
                                rgbdColorCameraInfoPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/color/camera_info");

                                // Configure color image publisher
                                var rgbdColorImageHeader = new HeaderSerializer();
                                rgbdColorImageHeader.Configure(rgbdCameraSensor, sensorLinkName);
                                var rgbdColorImageSerializer = new ImageMsgSerializer();
                                rgbdColorImageSerializer.Configure(rgbdCameraSensor, rgbdColorImageHeader, 1, 0); // Texture1 (color), RGB8
                                rgbdColorImagePublisher.serializer = rgbdColorImageSerializer;
                                rgbdColorImagePublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/color/image_raw");
                                break;
                            case "imu":
                                Debug.Log("sensor type 'imu' found");
                                // Add IMU sensor component
                                IMUSensor imuSensor = targetObject.AddComponent<IMUSensor>();

                                // Set update rate from URDF
                                var imuUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (imuUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(imuUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(imuSensor, updateRate, "IMU:" + sensorLinkName);
                                }

                                // Add IMU message publisher
                                IMUMsgPublisher imuMsgPublisher = targetObject.AddComponent<IMUMsgPublisher>();

                                // Set publisher update rate to match sensor
                                if (imuUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(imuUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(imuMsgPublisher, updateRate, "IMU:" + sensorLinkName);
                                }

                                // Use public API instead of Reflection
                                var imuHeader = new HeaderSerializer();
                                imuHeader.Configure(imuSensor, sensorLinkName);
                                var imuSerializer = new IMUMsgSerializer();
                                imuSerializer.Configure(imuSensor, imuHeader);
                                imuMsgPublisher.serializer = imuSerializer;
                                imuMsgPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/imu");
                                break;
                            case "gnss":
                                Debug.Log("sensor type 'gnss' found");
                                // Add GNSS sensor component
                                GNSSSensor gnssSensor = targetObject.AddComponent<GNSSSensor>();

                                // 測地原点 (Unity ワールド原点の緯度・経度・楕円体高)。
                                // シーン全体で 1 つの GeoCoordinateSystem を共有する。
                                XmlNode gnssOriginLatNode = sensor.SelectSingleNode("origin_latitude");
                                XmlNode gnssOriginLonNode = sensor.SelectSingleNode("origin_longitude");
                                XmlNode gnssOriginAltNode = sensor.SelectSingleNode("origin_altitude");
                                bool gnssOriginSpecified = gnssOriginLatNode != null || gnssOriginLonNode != null || gnssOriginAltNode != null;
                                GeoCoordinate gnssOrigin = new GeoCoordinate(
                                    TryParseDouble(gnssOriginLatNode?.InnerText, 35.71020206575301),
                                    TryParseDouble(gnssOriginLonNode?.InnerText, 139.81070039691542),
                                    TryParseDouble(gnssOriginAltNode?.InnerText, 3.0));
                                GeoCoordinateSystem gnssCoordinateSystem = GetOrCreateGeoCoordinateSystem(gnssOrigin, gnssOriginSpecified);
                                gnssSensor.Configure(gnssCoordinateSystem);

                                // Set update rate from URDF
                                var gnssUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (gnssUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(gnssUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(gnssSensor, updateRate, "GNSS:" + sensorLinkName);
                                }

                                // Add NavSatFix message publisher
                                NavSatFixMsgPublisher gnssMsgPublisher = targetObject.AddComponent<NavSatFixMsgPublisher>();

                                // Set publisher update rate to match sensor
                                if (gnssUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(gnssUpdateRateNode.InnerText);
                                    SetPublisherUpdateRate(gnssMsgPublisher, updateRate, "GNSS:" + sensorLinkName);
                                }

                                // 受信機モデルはシミュレータ側に置いてある。ROS ユーザは
                                // ロボットを spawn するだけで劣化込みの NavSatFix を得る。
                                // 空の情報源 (gnss_sky_view) は同じリンクから遅延解決するので
                                // URDF 内の記述順に依存しない。無ければ真値をそのまま報告する。
                                gnssSensor.ConfigureReceiver(TryParseIntNode(sensor.SelectSingleNode("seed"), 20260914));
                                var gnssReceiver = gnssSensor.model;
                                gnssReceiver.reconvergenceSeconds =
                                    TryParseFloat(sensor.SelectSingleNode("reconvergence_sec")?.InnerText,
                                                  gnssReceiver.reconvergenceSeconds);
                                gnssReceiver.lockSecondsForFix =
                                    TryParseFloat(sensor.SelectSingleNode("lock_seconds_for_fix")?.InnerText,
                                                  gnssReceiver.lockSecondsForFix);
                                gnssReceiver.wrongFixProbability =
                                    TryParseFloat(sensor.SelectSingleNode("wrong_fix_probability")?.InnerText,
                                                  gnssReceiver.wrongFixProbability);
                                gnssReceiver.startConverged =
                                    TryParseBoolNode(sensor.SelectSingleNode("start_converged"),
                                                     gnssReceiver.startConverged);
                                // false にすると乱数由来の誤差が消え、幾何が生む誤差だけが残る
                                // (同じ場所に戻れば同じ誤差になる)。回帰試験や実演向け。
                                gnssReceiver.stochasticError =
                                    TryParseBoolNode(sensor.SelectSingleNode("stochastic_error"),
                                                     gnssReceiver.stochasticError);

                                // Use public API instead of Reflection
                                var gnssHeader = new HeaderSerializer();
                                gnssHeader.Configure(gnssSensor, sensorLinkName);
                                var gnssSerializer = new NavSatFixMsgSerializer();
                                gnssSerializer.Configure(gnssSensor, gnssHeader);
                                // status と position_covariance が測位品質に追従する。
                                gnssSerializer.ConfigureSolution(gnssSensor);
                                gnssMsgPublisher.serializer = gnssSerializer;
                                gnssMsgPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/fix");
                                // 同じ GameObject に GnssSkyViewSensor も載るので、従うセンサを明示する。
                                gnssMsgPublisher.SyncTo(gnssSensor);

                                // NavSatFix の status は RTK Fix と Float を区別できない
                                // (どちらも GBAS_FIX)。gps_msgs/GPSFix の GPSStatus は
                                // STATUS_RTK_FIX / STATUS_RTK_FLOAT を持っているので、
                                // 区別も衛星配置も DOP もこちらで足りる。独自メッセージは不要。
                                GpsFixMsgPublisher gnssExtendedPublisher =
                                    targetObject.AddComponent<GpsFixMsgPublisher>();
                                gnssExtendedPublisher.SyncTo(gnssSensor);
                                if (gnssUpdateRateNode != null)
                                {
                                    SetPublisherUpdateRate(gnssExtendedPublisher,
                                        TryParseFloat(gnssUpdateRateNode.InnerText), "GNSS:" + sensorLinkName);
                                }
                                var gnssExtendedHeader = new HeaderSerializer();
                                gnssExtendedHeader.Configure(gnssSensor, sensorLinkName);
                                var gnssExtendedSerializer = new GpsFixMsgSerializer();
                                gnssExtendedSerializer.Configure(gnssSensor, gnssExtendedHeader);
                                gnssExtendedPublisher.serializer = gnssExtendedSerializer;
                                gnssExtendedPublisher.topicName = TrackPublishedTopic(robotObject.name,
                                    entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/extended_fix");

                                // 実機で使っている NMEA ドライバをそのまま向けられるように
                                // 生の文も出す。HILS 経路の gps_emulator はこれを pty に流すだけ。
                                if (TryParseBoolNode(sensor.SelectSingleNode("publish_nmea"), true))
                                {
                                    GnssNmeaPublisher gnssNmeaPublisher =
                                        targetObject.AddComponent<GnssNmeaPublisher>();
                                    gnssNmeaPublisher.Configure(gnssSensor, sensorLinkName);
                                    if (gnssUpdateRateNode != null)
                                    {
                                        gnssNmeaPublisher.frequency = TryParseFloat(gnssUpdateRateNode.InnerText);
                                    }
                                    gnssNmeaPublisher.topicName = TrackPublishedTopic(robotObject.name,
                                        entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/nmea");
                                }
                                break;
                            case "gnss_sky_view":
                                {
                                    Debug.Log("sensor type 'gnss_sky_view' found");
                                    // アンテナ位置から衛星ごとにレイを打ち、直達 / 反射 / 遮蔽を
                                    // 判定する。ROS へは publish しない: 同じリンクの
                                    // <sensor type="gnss"> が受信機モデルの入力として直接読み、
                                    // 衛星の見え方は gps_msgs/GPSFix の GPSStatus に載って出る。
                                    GnssSkyViewSensor skyViewSensor = targetObject.AddComponent<GnssSkyViewSensor>();

                                    int skySatellites = TryParseIntNode(sensor.SelectSingleNode("satellite_count"), 24);
                                    float skyMaskDeg = TryParseFloat(sensor.SelectSingleNode("elevation_mask")?.InnerText, 15.0f);
                                    int skySeed = TryParseIntNode(sensor.SelectSingleNode("seed"), 1);
                                    float skyRayDistance = TryParseFloat(sensor.SelectSingleNode("max_range")?.InnerText, 500.0f);
                                    // 雑草や磁気テープはトリガコライダで表現されており、衛星を遮って
                                    // よいものではないので既定では無視する。
                                    bool skyHitTriggers = TryParseBoolNode(sensor.SelectSingleNode("hit_triggers"), false);
                                    skyViewSensor.Configure(skySatellites, skyMaskDeg, skySeed, skyRayDistance, ~0,
                                        skyHitTriggers ? QueryTriggerInteraction.Collide : QueryTriggerInteraction.Ignore);

                                    // 1 バウンス反射 (NLOS) の探索。上半球を掃いたレイの
                                    // 当たり面から「その経路ならどの衛星から来たか」を逆算
                                    // する方式なので、面を事前に特定する必要はない。間隔を
                                    // 半分にするとレイ数は 4 倍になる。
                                    bool skyReflections = TryParseBoolNode(sensor.SelectSingleNode("reflections"), true);
                                    float skyReflectionSpacing =
                                        TryParseFloat(sensor.SelectSingleNode("reflection_spacing")?.InnerText, 2.5f);
                                    float skyReflectionLoss =
                                        TryParseFloat(sensor.SelectSingleNode("reflection_loss_db")?.InnerText, -13.0f);
                                    skyViewSensor.ConfigureReflections(skyReflections, skyReflectionSpacing,
                                        skyReflectionLoss);

                                    var skyUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                    float skyUpdateRate = skyUpdateRateNode != null
                                        ? TryParseFloat(skyUpdateRateNode.InnerText) : 0.0f;
                                    if (skyUpdateRateNode != null)
                                    {
                                        SetSensorUpdateRate(skyViewSensor, skyUpdateRate, "GnssSkyView:" + sensorLinkName);
                                    }
                                }
                                break;
                            case "magnetic_guide":
                                {
                                    Debug.Log("sensor type 'magnetic_guide' found");
                                    // 磁気誘導センサ (MGS1600 / UDS-1213 相当)。リンクの原点がセンサ
                                    // 面の中心、リンク +y が左、-z 方向へレイを打ってテープを探す。
                                    MagneticGuideSensor magneticSensor = targetObject.AddComponent<MagneticGuideSensor>();

                                    float magneticWidth = TryParseFloat(sensor.SelectSingleNode("width")?.InnerText, 0.16f);
                                    float magneticPitch = TryParseFloat(sensor.SelectSingleNode("pitch")?.InnerText, 0.001f);
                                    float magneticMinHeight = TryParseFloat(sensor.SelectSingleNode("min_height")?.InnerText, 0.01f);
                                    float magneticMaxHeight = TryParseFloat(sensor.SelectSingleNode("max_height")?.InnerText, 0.06f);
                                    float magneticNoise = TryParseFloat(sensor.SelectSingleNode("noise/stddev")?.InnerText, 0.0f);
                                    MagneticForkSelection magneticFork;
                                    switch (TryParseTextNode(sensor.SelectSingleNode("fork"), "nearest"))
                                    {
                                        case "left": magneticFork = MagneticForkSelection.Left; break;
                                        case "right": magneticFork = MagneticForkSelection.Right; break;
                                        case "nearest": magneticFork = MagneticForkSelection.Nearest; break;
                                        default:
                                            Debug.LogWarning($"magnetic_guide '{sensorLinkName}': unknown <fork>, using nearest");
                                            magneticFork = MagneticForkSelection.Nearest;
                                            break;
                                    }
                                    magneticSensor.Configure(magneticWidth, magneticPitch, magneticMinHeight,
                                        magneticMaxHeight, magneticFork, magneticNoise);

                                    var magneticUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                    float magneticUpdateRate = magneticUpdateRateNode != null
                                        ? TryParseFloat(magneticUpdateRateNode.InnerText) : 0.0f;
                                    if (magneticUpdateRateNode != null)
                                    {
                                        SetSensorUpdateRate(magneticSensor, magneticUpdateRate, "MagneticGuide:" + sensorLinkName);
                                    }

                                    MagneticGuideMsgPublisher magneticPublisher = targetObject.AddComponent<MagneticGuideMsgPublisher>();
                                    if (magneticUpdateRateNode != null)
                                    {
                                        SetPublisherUpdateRate(magneticPublisher, magneticUpdateRate, "MagneticGuide:" + sensorLinkName);
                                    }
                                    var magneticHeader = new HeaderSerializer();
                                    magneticHeader.Configure(magneticSensor, sensorLinkName);
                                    var magneticSerializer = new MagneticGuideMsgSerializer();
                                    magneticSerializer.Configure(magneticSensor, magneticHeader);
                                    magneticPublisher.serializer = magneticSerializer;
                                    magneticPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace,
                                        "/" + robotObject.name + "/" + sensorLinkName + "/magnetic_guide");
                                }
                                break;
                            case "contact":
                                Debug.Log("sensor type 'contact' found");
                                // 接触センサはリンクの ArticulationBody と同じ GameObject に
                                // 置く (OnCollision* はボディ持ちの GameObject に届くため)。
                                ContactSensor contactSensor = targetObject.AddComponent<ContactSensor>();
                                // ランタイム URDF インポートでは衝突ジオメトリが独自の
                                // ArticulationBody を持つ子 GameObject に載るため、センサ既定の
                                // 走査 (別ボディで打ち切り) では拾えない。リンク配下のコライダー
                                // (子リンクは除外) を明示的に登録する。
                                RegisterLinkCollidersToContactSensor(targetObject.transform, contactSensor, true);

                                var contactUpdateRateNode = sensor.SelectSingleNode("update_rate");
                                if (contactUpdateRateNode != null)
                                {
                                    float updateRate = TryParseFloat(contactUpdateRateNode.InnerText);
                                    SetSensorUpdateRate(contactSensor, updateRate, "Contact:" + sensorLinkName);
                                }

                                float contactUpdateRate = contactUpdateRateNode != null
                                    ? TryParseFloat(contactUpdateRateNode.InnerText) : 0.0f;

                                // 接触開始の回数 (std_msgs/Int32)。publish のたびに値が確定する
                                // Bool と違い、累積値なので途中の通が落ちても次の 1 通で追いつく。
                                // 送信キューが溢れる構成 (カメラを多数積む等) ではこちらが頼りになる。
                                Int32MsgPublisher contactCountPublisher = targetObject.AddComponent<Int32MsgPublisher>();
                                if (contactUpdateRateNode != null)
                                {
                                    SetPublisherUpdateRate(contactCountPublisher, contactUpdateRate, "ContactCount:" + sensorLinkName);
                                }
                                var contactCountSerializer = new Int32MsgSerializer();
                                contactCountSerializer.Configure(contactSensor);
                                contactCountPublisher.serializer = contactCountSerializer;
                                contactCountPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/contact_count");

                                // バンパー的な接触有無 (std_msgs/Bool)。既定は出す。
                                if (TryParseBoolNode(sensor.SelectSingleNode("publish_state"), true))
                                {
                                    BoolMsgPublisher contactBoolPublisher = targetObject.AddComponent<BoolMsgPublisher>();
                                    if (contactUpdateRateNode != null)
                                    {
                                        SetPublisherUpdateRate(contactBoolPublisher, contactUpdateRate, "Contact:" + sensorLinkName);
                                    }
                                    var contactBoolSerializer = new BoolMsgSerializer();
                                    contactBoolSerializer.Configure(contactSensor);
                                    contactBoolPublisher.serializer = contactBoolSerializer;
                                    contactBoolPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/contact");
                                }

                                // 正味の接触レンチ (geometry_msgs/WrenchStamped, センサリンク系)。
                                // 力を見ない用途では丸ごと無駄なので URDF で止められる。
                                if (TryParseBoolNode(sensor.SelectSingleNode("publish_wrench"), true))
                                {
                                    WrenchStampedMsgPublisher contactWrenchPublisher = targetObject.AddComponent<WrenchStampedMsgPublisher>();
                                    if (contactUpdateRateNode != null)
                                    {
                                        SetPublisherUpdateRate(contactWrenchPublisher, contactUpdateRate, "Contact:" + sensorLinkName);
                                    }
                                    var contactHeader = new HeaderSerializer();
                                    contactHeader.Configure(contactSensor, sensorLinkName);
                                    var contactWrenchSerializer = new WrenchStampedMsgSerializer();
                                    contactWrenchSerializer.Configure(contactSensor, contactHeader);
                                    contactWrenchPublisher.serializer = contactWrenchSerializer;
                                    contactWrenchPublisher.topicName = TrackPublishedTopic(robotObject.name, entityNamespace, "/" + robotObject.name + "/" + sensorLinkName + "/contact/wrench");
                                }
                                break;
                            case "thruster":
                                Debug.Log("sensor type 'thruster' found");
                                string thrusterId = sensor.Attributes?["id"]?.Value;
                                string thrusterObjectName = string.IsNullOrEmpty(thrusterId)
                                    ? sensorLinkName + "_thruster"
                                    : sensorLinkName + "_" + thrusterId + "_thruster";

                                GameObject thrusterObject = new GameObject(thrusterObjectName);
                                thrusterObject.transform.SetParent(targetObject.transform, false);

                                XmlNode thrusterOriginNode = sensor.SelectSingleNode("origin");
                                Vector3 thrusterLocalPosition = Vector3.zero;
                                Vector3 thrusterLocalRpy = Vector3.zero;
                                if (thrusterOriginNode != null)
                                {
                                    thrusterLocalPosition = ParseVector3Attribute(thrusterOriginNode, "xyz", Vector3.zero);
                                    thrusterLocalRpy = ParseVector3Attribute(thrusterOriginNode, "rpy", Vector3.zero);
                                }

                                thrusterObject.transform.localPosition = thrusterLocalPosition;
                                thrusterObject.transform.localRotation = Quaternion.Euler(
                                    thrusterLocalRpy.x * Mathf.Rad2Deg,
                                    thrusterLocalRpy.y * Mathf.Rad2Deg,
                                    thrusterLocalRpy.z * Mathf.Rad2Deg);

                                Vector3 axis = Vector3.forward;
                                XmlNode axisNode = sensor.SelectSingleNode("axis");
                                if (axisNode != null)
                                {
                                    axis = ParseVector3Attribute(axisNode, "xyz", Vector3.forward);
                                }

                                float maxForce = 100f;
                                XmlNode maxForceNode = sensor.SelectSingleNode("max_force");
                                if (maxForceNode != null)
                                {
                                    maxForce = TryParseFloat(maxForceNode.InnerText, maxForce);
                                }

                                float initialThrottle = 0f;
                                XmlNode initialThrottleNode = sensor.SelectSingleNode("initial_throttle");
                                if (initialThrottleNode != null)
                                {
                                    initialThrottle = TryParseFloat(initialThrottleNode.InnerText, initialThrottle);
                                }

                                string commandTopic = null;
                                XmlNode commandTopicNode = sensor.SelectSingleNode("command_topic");
                                if (commandTopicNode != null)
                                {
                                    commandTopic = commandTopicNode.InnerText;
                                }

                                LinkThruster thruster = thrusterObject.AddComponent<LinkThruster>();
                                thruster.targetBody = targetObject.GetComponent<ArticulationBody>();
                                thruster.localDirection = axis;
                                thruster.maxForce = maxForce;
                                thruster.command = initialThrottle;
                                if (!string.IsNullOrEmpty(commandTopic))
                                {
                                    thruster.topicName = ApplyNamespace(entityNamespace, commandTopic);
                                }
                                break;
                            case "body_twist_drive":
                                Debug.Log("sensor type 'body_twist_drive' found");
                                // 車体速度で直接動かす駆動要素。オムニホイールの
                                // 置き換え用で、車輪リンクを持たない機体に付ける。
                                // 力は連結全体を動かすので、根の ArticulationBody を
                                // 対象にする (name はコンポーネントの置き場所を
                                // 決めるだけ)。
                                ArticulationBody driveRoot = GetEntityRootBody(robotObject);
                                if (driveRoot == null)
                                {
                                    Debug.LogWarning(
                                        "body_twist_drive: ArticulationBody が見つからないので付けない");
                                    break;
                                }

                                GameObject driveObject = new GameObject(sensorLinkName + "_body_twist_drive");
                                driveObject.transform.SetParent(targetObject.transform, false);

                                BodyTwistDrive drive = driveObject.AddComponent<BodyTwistDrive>();
                                drive.targetBody = driveRoot;

                                // 既定のトピック名はセンサと同じ /<エンティティ名>/... 形式に
                                // する。spawn_entity は entity_namespace を空で投げてくるので、
                                // LinkThruster のように command_topic をそのまま使うと、
                                // 同じ URDF から作った全機体が 1 本のトピックを共有して
                                // しまい、8 台が一斉に同じ指令で動く。
                                XmlNode driveTopicNode = sensor.SelectSingleNode("command_topic");
                                drive.topicName = driveTopicNode != null
                                    ? ApplyNamespace(entityNamespace, driveTopicNode.InnerText)
                                    : "/" + robotObject.name + "/cmd_vel";

                                XmlNode maxLinVelNode = sensor.SelectSingleNode("max_linear_velocity");
                                if (maxLinVelNode != null)
                                {
                                    drive.maxLinearVelocity =
                                        TryParseFloat(maxLinVelNode.InnerText, drive.maxLinearVelocity);
                                }
                                XmlNode maxAngVelNode = sensor.SelectSingleNode("max_angular_velocity");
                                if (maxAngVelNode != null)
                                {
                                    drive.maxAngularVelocity =
                                        TryParseFloat(maxAngVelNode.InnerText, drive.maxAngularVelocity);
                                }
                                XmlNode maxLinAccNode = sensor.SelectSingleNode("max_linear_acceleration");
                                if (maxLinAccNode != null)
                                {
                                    drive.maxLinearAcceleration =
                                        TryParseFloat(maxLinAccNode.InnerText, drive.maxLinearAcceleration);
                                }
                                XmlNode maxAngAccNode = sensor.SelectSingleNode("max_angular_acceleration");
                                if (maxAngAccNode != null)
                                {
                                    drive.maxAngularAcceleration =
                                        TryParseFloat(maxAngAccNode.InnerText, drive.maxAngularAcceleration);
                                }
                                XmlNode driveTimeoutNode = sensor.SelectSingleNode("command_timeout");
                                if (driveTimeoutNode != null)
                                {
                                    drive.commandTimeout =
                                        TryParseFloat(driveTimeoutNode.InnerText, drive.commandTimeout);
                                }
                                XmlNode driveDebugNode = sensor.SelectSingleNode("debug_interval");
                                if (driveDebugNode != null)
                                {
                                    drive.debugInterval =
                                        TryParseFloat(driveDebugNode.InnerText, drive.debugInterval);
                                }
                                break;
                            default:
                                Debug.Log("undefined sensor type found");
                                break;
                        }
                    }
                }
            }
        }

        // エディタ依存の DestroyImmediate の代わりに Destroy を利用
        GameObject.Destroy(robotObject.GetComponent<Controller>());

        return spawnEntityResponse;
    }

    /// <summary>
    /// エディタ用コルーチンをMonoBehaviourのStartCoroutineで代替するためのラッパー
    /// </summary>
    private Task<GameObject> WaitForCoroutine(IEnumerator<GameObject> coroutine)
    {
        var tcs = new TaskCompletionSource<GameObject>();
        StartCoroutine(HandleCoroutine(coroutine, tcs));
        return tcs.Task;
    }

    private IEnumerator HandleCoroutine(IEnumerator<GameObject> coroutine, TaskCompletionSource<GameObject> tcs)
    {
        GameObject result = null;
        while (coroutine.MoveNext())
        {
            // コルーチンの戻り値（GameObject）が返された場合は保持
            if (coroutine.Current != null)
            {
                result = coroutine.Current;
            }
            yield return null;
        }
        tcs.SetResult(result);
    }

    // 指定された名前の子オブジェクトを再帰的に検索
    private static GameObject FindInChildrenByName(Transform parent, string name)
    {
        if (parent.name == name)
            return parent.gameObject;

        foreach (Transform child in parent)
        {
            GameObject result = FindInChildrenByName(child, name);
            if (result != null)
                return result;
        }
        return null;
    }

    // 指定のコンポーネントを持つ子オブジェクト群を収集
    private static List<GameObject> GetChildObjectsWithComponent<T>(GameObject parent) where T : Component
    {
        List<GameObject> objectsWithComponent = new List<GameObject>();
        foreach (Transform child in parent.transform)
        {
            if (child.GetComponent<T>() != null)
                objectsWithComponent.Add(child.gameObject);
        }
        return objectsWithComponent;
    }

    /// <summary>
    /// エンティティのルート GameObject を (position, rotation) に置き、配下の
    /// root ArticulationBody をすべてそこへテレポートする。
    /// </summary>
    /// <remarks>
    /// ArticulationBody の姿勢はソルバが持つので、ルートの transform を書いても
    /// ボディは動かない。以前は「最初の UrdfLink のボディ」だけをテレポートしていたが、
    /// URDF のルートが <c>world</c> リンク (inertial も joint も無い) のときは world に
    /// ボディが付かず、fixed で吊られた子リンクがそれぞれ独立した root ボディになる。
    /// その場合は何もテレポートされず、initial_pose が黙って無視されて全部が原点に
    /// 残っていた (雑草・磁気テープのコース・固定センサ台など、world 固定の
    /// エンティティを原点以外に置けなかった)。
    ///
    /// ここでは root ボディ (<see cref="ArticulationBody.isRoot"/>) を全部集め、ルート
    /// GameObject を動かした直後の transform (階層で連動して動いている) をそのまま
    /// 物理側へ写す。ルート GameObject からの相対姿勢 (fixed joint の origin) が保たれる。
    /// world 直下の fixed リンクは immovable にして床へ落ちないようにする。
    /// それ以外の root (通常のロボットの base_link) は immovable=false。
    /// </remarks>
    private void PlaceEntityRootBodies(GameObject entity, Vector3 position, Quaternion rotation, bool zeroVelocity)
    {
        entity.transform.SetPositionAndRotation(position, rotation);

        List<GameObject> links = GetChildObjectsWithComponent<UrdfLink>(entity);
        UrdfLink baseLink = links.Count > 0 ? links[0].GetComponent<UrdfLink>() : null;
        if (baseLink != null)
        {
            baseLink.IsBaseLink = true;
        }
        bool worldRooted = baseLink != null && baseLink.name == "world";

        // デスポーン済みのボディの記録を捨てる。
        m_RootBodyLocalPose.Keys.Where(b => b == null).ToList().ForEach(b => m_RootBodyLocalPose.Remove(b));

        foreach (ArticulationBody body in entity.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (!body.isRoot)
            {
                continue;
            }
            // 目標姿勢 = ルート GameObject 基準の「スポーン時の相対姿勢」。物理が動いた
            // 後の transform はボディの現在地 (床に落ちた後など) を指しているので、
            // リセットではそれを使ってはいけない。初回 (スポーン時) はまだ物理が
            // 動いていないので、階層で連動した transform がそのまま URDF どおりの
            // 相対姿勢になる。それを記録し、以後はそこへ戻す。
            (Vector3 localPosition, Quaternion localRotation) localPose;
            if (!m_RootBodyLocalPose.TryGetValue(body, out localPose))
            {
                localPose = (entity.transform.InverseTransformPoint(body.transform.position),
                             Quaternion.Inverse(entity.transform.rotation) * body.transform.rotation);
                m_RootBodyLocalPose[body] = localPose;
            }
            Vector3 targetPosition = entity.transform.TransformPoint(localPose.localPosition);
            Quaternion targetRotation = entity.transform.rotation * localPose.localRotation;
            body.TeleportRoot(targetPosition, targetRotation);
            if (zeroVelocity)
            {
                // TeleportRoot はルートの速度を消さない。残すとテレポート直後に
                // そのまま走り出して初期位置から離れてしまう。
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }
            body.PublishTransform();

            bool fixedToWorld = body.name == "world";
            if (worldRooted)
            {
                // world の直下 (root ボディ) に fixed で吊られたリンクは世界に固定。
                UrdfJoint joint = body.GetComponent<UrdfJoint>();
                fixedToWorld |= joint == null || joint.JointType == UrdfJoint.JointTypes.Fixed;
            }
            body.immovable = fixedToWorld;
        }
    }

    // 子孫オブジェクトから ArticulationBody を再帰的に検索
    public static List<GameObject> FindArticulationBodyObjectsInChildren(GameObject parent)
    {
        List<GameObject> articulationBodies = new List<GameObject>();
        SearchArticulationBodies(parent.transform, articulationBodies);
        return articulationBodies;
    }

    private static void SearchArticulationBodies(Transform parent, List<GameObject> articulationBodies)
    {
        ArticulationBody articulationBody = parent.GetComponent<ArticulationBody>();
        if (articulationBody != null)
        {
            articulationBodies.Add(parent.gameObject);
        }
        foreach (Transform child in parent)
        {
            SearchArticulationBodies(child, articulationBodies);
        }
    }

    /// <summary>
    /// UnitySensorの更新レートを設定する（リフレクションを使用）
    /// </summary>
    // 指定リンク配下のコライダーを接触センサへ登録する。子リンク (UrdfLink) の
    // 配下は別リンクの接触なので除外する。
    //
    // 登録には 2 つの意味がある。
    //  - このリンクの接触として数える対象を決める (RegisterOwnCollider)
    //  - コライダー側の GameObject にも中継を置く (RegisterCollider)
    // 加えて、リンク自身が ArticulationBody を持たない場合は直近の祖先ボディへ中継を
    // 張る。fixed 関節のリンクは親と剛結合なのでボディを持たず、コライダーは祖先の
    // ボディに属する。Unity は衝突コールバックをボディを持つ GameObject にしか送らない
    // ため、これが無いとセンサに何も届かない。祖先へ張ると車体全体の接触が入ってくるが、
    // 上の RegisterOwnCollider で自分の板に当たったものだけに絞られる。
    private static void RegisterLinkCollidersToContactSensor(Transform node, ContactSensor sensor, bool isRoot)
    {
        if (isRoot)
        {
            AttachContactSensorToOwningBody(node, sensor);
        }
        if (!isRoot && node.GetComponent<UrdfLink>() != null)
        {
            return;
        }
        foreach (Collider collider in node.GetComponents<Collider>())
        {
            sensor.RegisterOwnCollider(collider);
            sensor.RegisterCollider(collider);
        }
        for (int i = 0; i < node.childCount; i++)
        {
            RegisterLinkCollidersToContactSensor(node.GetChild(i), sensor, false);
        }
    }

    // センサの載ったリンクがボディを持たないとき、直近の祖先ボディへ中継を張る。
    private static void AttachContactSensorToOwningBody(Transform link, ContactSensor sensor)
    {
        if (link.GetComponent<ArticulationBody>() != null || link.GetComponent<Rigidbody>() != null)
        {
            return;
        }
        for (Transform t = link.parent; t != null; t = t.parent)
        {
            if (t.GetComponent<ArticulationBody>() != null || t.GetComponent<Rigidbody>() != null)
            {
                sensor.RegisterBodyRelay(t.gameObject);
                return;
            }
        }
        Debug.LogWarning($"contact sensor on {link.name} has no body above it; " +
                         "it will not report anything.");
    }

    // 測地原点 (GeoCoordinateSystem) はシーン全体で 1 つを共有する。既にあれば
    // それを返し (最初にスポーンしたロボットの原点が勝つ)、後から違う原点を
    // 指定した URDF には警告だけ出して無視する。無ければ生成して origin を設定する。
    private static GeoCoordinateSystem GetOrCreateGeoCoordinateSystem(GeoCoordinate origin, bool originSpecified)
    {
        GeoCoordinateSystem existing = FindFirstObjectByType<GeoCoordinateSystem>();
        if (existing != null)
        {
            GeoCoordinate current = existing.coordinate;
            if (originSpecified &&
                (Math.Abs(current.latitude - origin.latitude) > 1e-9 ||
                 Math.Abs(current.longitude - origin.longitude) > 1e-9 ||
                 Math.Abs(current.altitude - origin.altitude) > 1e-6))
            {
                Debug.LogWarning(
                    $"GNSS: GeoCoordinateSystem already exists with origin ({current.latitude}, {current.longitude}, {current.altitude}); " +
                    $"ignoring requested origin ({origin.latitude}, {origin.longitude}, {origin.altitude}). First spawned robot wins.");
            }
            return existing;
        }

        GameObject geoObject = new GameObject("GeoCoordinateSystem");
        GeoCoordinateSystem coordinateSystem = geoObject.AddComponent<GeoCoordinateSystem>();
        coordinateSystem.Configure(origin);
        Debug.Log($"GNSS: created GeoCoordinateSystem with origin ({origin.latitude}, {origin.longitude}, {origin.altitude})");
        return coordinateSystem;
    }

    // 緯度・経度は float では精度が足りない (1e-5 deg ≒ 1 m) ので double で読む。
    private static double TryParseDouble(string value, double defaultValue)
    {
        return double.TryParse(value, out double result) ? result : defaultValue;
    }

    private static void SetSensorUpdateRate(UnitySensors.Sensor.UnitySensor sensor, float updateRate, string sensorName)
    {
        Debug.Log($"Setting {sensorName} update rate to: {updateRate} Hz");

        var unitySensorType = typeof(UnitySensors.Sensor.UnitySensor);
        var bindingFlags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance;

        // Set _frequency
        var frequencyField = unitySensorType.GetField("_frequency", bindingFlags);
        if (frequencyField != null)
        {
            frequencyField.SetValue(sensor, updateRate);
            Debug.Log($"  _frequency set to: {updateRate}");
        }
        else
        {
            Debug.LogError($"  Failed to get _frequency field for {sensorName}");
        }

        // Set _frequency_inv
        var frequencyInvField = unitySensorType.GetField("_frequency_inv", bindingFlags);
        if (frequencyInvField != null)
        {
            float invValue = 1.0f / updateRate;
            frequencyInvField.SetValue(sensor, invValue);
            Debug.Log($"  _frequency_inv set to: {invValue}");
        }
        else
        {
            Debug.LogError($"  Failed to get _frequency_inv field for {sensorName}");
        }

        // Reset _dt
        var dtField = unitySensorType.GetField("_dt", bindingFlags);
        if (dtField != null)
        {
            dtField.SetValue(sensor, 0.0f);
            Debug.Log($"  _dt reset to 0");
        }
    }

    /// <summary>
    /// RosMsgPublisherの更新レートを設定する（リフレクションを使用）
    /// </summary>
    /// <summary>
    /// URDF の真偽値ノードを読む。ノードが無いときは既定値をそのまま返すので、
    /// 指定を書き足していない既存の記述は従来どおりの挙動になる。
    /// </summary>
    /// <remarks>
    /// SDF/URDF では true/false と 1/0 のどちらも見かけるため両方受ける。
    /// 解釈できない値は既定値に倒したうえで警告する。黙って false 扱いにすると
    /// 綴り間違いでトピックが消え、原因が分かりにくいため。
    /// </remarks>
    private static bool TryParseBoolNode(System.Xml.XmlNode node, bool defaultValue)
    {
        if (node == null) return defaultValue;

        string text = node.InnerText.Trim();
        if (text.Equals("true", System.StringComparison.OrdinalIgnoreCase) || text == "1") return true;
        if (text.Equals("false", System.StringComparison.OrdinalIgnoreCase) || text == "0") return false;

        Debug.LogWarning($"Cannot read '{text}' as a boolean; using {defaultValue}");
        return defaultValue;
    }

    /// <summary>
    /// URDF の文字列ノードを読む。空白は落とし、大小文字は無視して小文字で返す。
    /// ノードが無ければ既定値。
    /// </summary>
    private static string TryParseTextNode(System.Xml.XmlNode node, string defaultValue)
    {
        if (node == null) return defaultValue;
        string text = node.InnerText.Trim().ToLowerInvariant();
        return text.Length == 0 ? defaultValue : text;
    }

    /// <summary>
    /// URDF の整数ノードを読む。読めない値は既定値に倒したうえで警告する。
    /// </summary>
    private static int TryParseIntNode(System.Xml.XmlNode node, int defaultValue)
    {
        if (node == null) return defaultValue;
        if (int.TryParse(node.InnerText.Trim(), out int value)) return value;

        Debug.LogWarning($"Cannot read '{node.InnerText.Trim()}' as an integer; using {defaultValue}");
        return defaultValue;
    }

    private static void SetPublisherUpdateRate(MonoBehaviour publisher, float updateRate, string publisherName)
    {
        Debug.Log($"Setting {publisherName} publisher update rate to: {updateRate} Hz");

        var bindingFlags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance;

        // Search through the inheritance hierarchy for the fields
        System.Type currentType = publisher.GetType();
        System.Reflection.FieldInfo frequencyField = null;
        System.Reflection.FieldInfo frequencyInvField = null;
        System.Reflection.FieldInfo dtField = null;

        while (currentType != null && currentType != typeof(MonoBehaviour))
        {
            if (frequencyField == null)
                frequencyField = currentType.GetField("_frequency", bindingFlags);
            if (frequencyInvField == null)
                frequencyInvField = currentType.GetField("_frequency_inv", bindingFlags);
            if (dtField == null)
                dtField = currentType.GetField("_dt", bindingFlags);

            if (frequencyField != null && frequencyInvField != null && dtField != null)
                break;

            currentType = currentType.BaseType;
        }

        // Set _frequency
        if (frequencyField != null)
        {
            frequencyField.SetValue(publisher, updateRate);
            Debug.Log($"  Publisher _frequency set to: {updateRate}");
        }
        else
        {
            Debug.LogError($"  Failed to get _frequency field for {publisherName}");
        }

        // Set _frequency_inv
        if (frequencyInvField != null)
        {
            float invValue = 1.0f / updateRate;
            frequencyInvField.SetValue(publisher, invValue);
            Debug.Log($"  Publisher _frequency_inv set to: {invValue}");
        }
        else
        {
            Debug.LogError($"  Failed to get _frequency_inv field for {publisherName}");
        }

        // Reset _dt
        if (dtField != null)
        {
            dtField.SetValue(publisher, 0.0f);
            Debug.Log($"  Publisher _dt reset to 0");
        }
    }

    /// <summary>
    /// URDF(ROS)座標系のクォータニオンを Unity 座標系のクォータニオンに変換する
    /// </summary>
    public static Quaternion ConvertQuaternion(Quaternion qURDF)
    {
        return Quaternion.Euler(
            qURDF.eulerAngles.y,
            -qURDF.eulerAngles.z,
            -qURDF.eulerAngles.x
        );
    }

    /// <summary>
    /// XMLノードからHydrodynamicParametersを解析する
    /// </summary>
    /// <param name="node">hydrodynamics XMLノード</param>
    /// <param name="defaults">デフォルト値（nullの場合は組み込みデフォルトを使用）</param>
    /// <returns>解析されたパラメータ</returns>
    private HydrodynamicParameters ParseHydrodynamicsNode(XmlNode node, HydrodynamicParameters defaults)
    {
        // デフォルト値を設定（指定がなければ組み込みデフォルト）
        var p = new HydrodynamicParameters();
        if (defaults != null)
        {
            // デフォルト値をコピー
            p.waterDensity = defaults.waterDensity;
            p.airDensity = defaults.airDensity;
            p.waterViscosity = defaults.waterViscosity;
            p.velocityReference = defaults.velocityReference;
            p.C_PD1 = defaults.C_PD1;
            p.C_PD2 = defaults.C_PD2;
            p.f_P = defaults.f_P;
            p.C_SD1 = defaults.C_SD1;
            p.C_SD2 = defaults.C_SD2;
            p.f_S = defaults.f_S;
            p.slammingPower = defaults.slammingPower;
            p.maxAcceleration = defaults.maxAcceleration;
            p.slammingMultiplier = defaults.slammingMultiplier;
            p.airResistanceCoefficient = defaults.airResistanceCoefficient;
            p.enableViscousResistance = defaults.enableViscousResistance;
            p.enablePressureDrag = defaults.enablePressureDrag;
            p.enableSlammingForce = defaults.enableSlammingForce;
            p.enableAirResistance = defaults.enableAirResistance;
        }

        if (node == null) return p;

        // 各パラメータを読み込み（指定があれば上書き）
        var waterDensityNode = node.SelectSingleNode("water_density");
        if (waterDensityNode != null)
            p.waterDensity = TryParseFloat(waterDensityNode.InnerText, p.waterDensity);

        var airDensityNode = node.SelectSingleNode("air_density");
        if (airDensityNode != null)
            p.airDensity = TryParseFloat(airDensityNode.InnerText, p.airDensity);

        var velocityRefNode = node.SelectSingleNode("velocity_reference");
        if (velocityRefNode != null)
            p.velocityReference = TryParseFloat(velocityRefNode.InnerText, p.velocityReference);

        // Pressure Drag
        var pressureDragNode = node.SelectSingleNode("pressure_drag");
        if (pressureDragNode != null)
        {
            var cpd1 = pressureDragNode.SelectSingleNode("C_PD1");
            if (cpd1 != null) p.C_PD1 = TryParseFloat(cpd1.InnerText, p.C_PD1);

            var cpd2 = pressureDragNode.SelectSingleNode("C_PD2");
            if (cpd2 != null) p.C_PD2 = TryParseFloat(cpd2.InnerText, p.C_PD2);

            var fp = pressureDragNode.SelectSingleNode("f_P");
            if (fp != null) p.f_P = TryParseFloat(fp.InnerText, p.f_P);
        }

        // Suction Drag
        var suctionDragNode = node.SelectSingleNode("suction_drag");
        if (suctionDragNode != null)
        {
            var csd1 = suctionDragNode.SelectSingleNode("C_SD1");
            if (csd1 != null) p.C_SD1 = TryParseFloat(csd1.InnerText, p.C_SD1);

            var csd2 = suctionDragNode.SelectSingleNode("C_SD2");
            if (csd2 != null) p.C_SD2 = TryParseFloat(csd2.InnerText, p.C_SD2);

            var fs = suctionDragNode.SelectSingleNode("f_S");
            if (fs != null) p.f_S = TryParseFloat(fs.InnerText, p.f_S);
        }

        // Slamming
        var slammingNode = node.SelectSingleNode("slamming");
        if (slammingNode != null)
        {
            var power = slammingNode.SelectSingleNode("power");
            if (power != null) p.slammingPower = TryParseFloat(power.InnerText, p.slammingPower);

            var maxAcc = slammingNode.SelectSingleNode("max_acceleration");
            if (maxAcc != null) p.maxAcceleration = TryParseFloat(maxAcc.InnerText, p.maxAcceleration);

            var mult = slammingNode.SelectSingleNode("multiplier");
            if (mult != null) p.slammingMultiplier = TryParseFloat(mult.InnerText, p.slammingMultiplier);
        }

        // Air Resistance
        var airResNode = node.SelectSingleNode("air_resistance");
        if (airResNode != null)
        {
            var coeff = airResNode.SelectSingleNode("coefficient");
            if (coeff != null) p.airResistanceCoefficient = TryParseFloat(coeff.InnerText, p.airResistanceCoefficient);
        }

        // Enable/Disable flags
        var enableNode = node.SelectSingleNode("enable");
        if (enableNode != null)
        {
            var viscous = enableNode.SelectSingleNode("viscous_resistance");
            if (viscous != null) p.enableViscousResistance = viscous.InnerText.ToLower() == "true";

            var pressure = enableNode.SelectSingleNode("pressure_drag");
            if (pressure != null) p.enablePressureDrag = pressure.InnerText.ToLower() == "true";

            var slamming = enableNode.SelectSingleNode("slamming_force");
            if (slamming != null) p.enableSlammingForce = slamming.InnerText.ToLower() == "true";

            var air = enableNode.SelectSingleNode("air_resistance");
            if (air != null) p.enableAirResistance = air.InnerText.ToLower() == "true";
        }

        return p;
    }

    /// <summary>
    /// XMLノードからAeroSurfaceParametersを解析する
    /// </summary>
    /// <param name="node">aerodynamics/aerodynamic_surface XMLノード</param>
    /// <param name="defaults">デフォルト値（nullの場合は組み込みデフォルトを使用）</param>
    /// <returns>解析されたパラメータ</returns>
    private AeroSurfaceParameters ParseAerodynamicsNode(XmlNode node, AeroSurfaceParameters defaults)
    {
        var p = new AeroSurfaceParameters();
        if (defaults != null)
        {
            // デフォルト値をコピー
            p.chord = defaults.chord;
            p.span = defaults.span;
            p.autoAspectRatio = defaults.autoAspectRatio;
            p.aspectRatio = defaults.aspectRatio;
            p.liftSlope = defaults.liftSlope;
            p.zeroLiftAoA = defaults.zeroLiftAoA;
            // 空気/水中別のストール角
            p.stallAngleHighAir = defaults.stallAngleHighAir;
            p.stallAngleLowAir = defaults.stallAngleLowAir;
            p.stallAngleHighWater = defaults.stallAngleHighWater;
            p.stallAngleLowWater = defaults.stallAngleLowWater;
            // 空気/水中別の摩擦係数
            p.skinFrictionAir = defaults.skinFrictionAir;
            p.skinFrictionWater = defaults.skinFrictionWater;
            p.flapFraction = defaults.flapFraction;
            p.maxFlapAngle = defaults.maxFlapAngle;
            p.fluidMedium = defaults.fluidMedium;
            // 空気/水中別の密度
            p.airDensity = defaults.airDensity;
            p.waterDensity = defaults.waterDensity;
            // 動粘度
            p.airKinematicViscosity = defaults.airKinematicViscosity;
            p.waterKinematicViscosity = defaults.waterKinematicViscosity;
            // キャビテーション
            p.enableCavitation = defaults.enableCavitation;
            p.cavitationThreshold = defaults.cavitationThreshold;
        }

        if (node == null) return p;

        // Geometry
        var chordNode = node.SelectSingleNode("chord");
        if (chordNode != null)
            p.chord = TryParseFloat(chordNode.InnerText, p.chord);

        var spanNode = node.SelectSingleNode("span");
        if (spanNode != null)
            p.span = TryParseFloat(spanNode.InnerText, p.span);

        var arNode = node.SelectSingleNode("aspect_ratio");
        if (arNode != null)
        {
            p.aspectRatio = TryParseFloat(arNode.InnerText, p.aspectRatio);
            p.autoAspectRatio = false;
        }

        var autoArAttr = node.Attributes?["auto_aspect_ratio"];
        if (autoArAttr != null)
            p.autoAspectRatio = autoArAttr.Value.ToLower() == "true";

        // Lift characteristics
        var liftSlopeNode = node.SelectSingleNode("lift_slope");
        if (liftSlopeNode != null)
            p.liftSlope = TryParseFloat(liftSlopeNode.InnerText, p.liftSlope);

        var zeroLiftNode = node.SelectSingleNode("zero_lift_aoa");
        if (zeroLiftNode != null)
            p.zeroLiftAoA = TryParseFloat(zeroLiftNode.InnerText, p.zeroLiftAoA);

        // ストール角 - 後方互換性のため単一値も対応
        var stallHighNode = node.SelectSingleNode("stall_angle_high");
        if (stallHighNode != null)
        {
            float val = TryParseFloat(stallHighNode.InnerText, p.stallAngleHighAir);
            p.stallAngleHighAir = val;
            p.stallAngleHighWater = val * 0.8f; // 水中は低め
        }

        var stallLowNode = node.SelectSingleNode("stall_angle_low");
        if (stallLowNode != null)
        {
            float val = TryParseFloat(stallLowNode.InnerText, p.stallAngleLowAir);
            p.stallAngleLowAir = val;
            p.stallAngleLowWater = val * 0.8f;
        }

        // 空気用ストール角（明示的指定）
        var stallHighAirNode = node.SelectSingleNode("stall_angle_high_air");
        if (stallHighAirNode != null)
            p.stallAngleHighAir = TryParseFloat(stallHighAirNode.InnerText, p.stallAngleHighAir);

        var stallLowAirNode = node.SelectSingleNode("stall_angle_low_air");
        if (stallLowAirNode != null)
            p.stallAngleLowAir = TryParseFloat(stallLowAirNode.InnerText, p.stallAngleLowAir);

        // 水中用ストール角（明示的指定）
        var stallHighWaterNode = node.SelectSingleNode("stall_angle_high_water");
        if (stallHighWaterNode != null)
            p.stallAngleHighWater = TryParseFloat(stallHighWaterNode.InnerText, p.stallAngleHighWater);

        var stallLowWaterNode = node.SelectSingleNode("stall_angle_low_water");
        if (stallLowWaterNode != null)
            p.stallAngleLowWater = TryParseFloat(stallLowWaterNode.InnerText, p.stallAngleLowWater);

        // Drag characteristics - 後方互換性のため単一値も対応
        var skinFrictionNode = node.SelectSingleNode("skin_friction");
        if (skinFrictionNode != null)
        {
            float val = TryParseFloat(skinFrictionNode.InnerText, p.skinFrictionAir);
            p.skinFrictionAir = val;
            p.skinFrictionWater = val * 0.5f; // 水中は低め
        }

        // 空気用摩擦係数（明示的指定）
        var skinFrictionAirNode = node.SelectSingleNode("skin_friction_air");
        if (skinFrictionAirNode != null)
            p.skinFrictionAir = TryParseFloat(skinFrictionAirNode.InnerText, p.skinFrictionAir);

        // 水中用摩擦係数（明示的指定）
        var skinFrictionWaterNode = node.SelectSingleNode("skin_friction_water");
        if (skinFrictionWaterNode != null)
            p.skinFrictionWater = TryParseFloat(skinFrictionWaterNode.InnerText, p.skinFrictionWater);

        // Control surface
        var flapFractionNode = node.SelectSingleNode("flap_fraction");
        if (flapFractionNode != null)
            p.flapFraction = TryParseFloat(flapFractionNode.InnerText, p.flapFraction);

        var maxFlapNode = node.SelectSingleNode("max_flap_angle");
        if (maxFlapNode != null)
            p.maxFlapAngle = TryParseFloat(maxFlapNode.InnerText, p.maxFlapAngle);

        // Fluid properties
        var fluidMediumNode = node.SelectSingleNode("fluid_medium");
        if (fluidMediumNode != null)
        {
            string medium = fluidMediumNode.InnerText.ToLower();
            p.fluidMedium = medium switch
            {
                "water" => FluidMedium.Water,
                "auto" => FluidMedium.Auto,
                _ => FluidMedium.Air
            };
        }

        // 後方互換性: 単一の fluid_density
        var fluidDensityNode = node.SelectSingleNode("fluid_density");
        if (fluidDensityNode != null)
        {
            float density = TryParseFloat(fluidDensityNode.InnerText, p.airDensity);
            // 密度値から空気か水かを推測
            if (density > 500f)
                p.waterDensity = density;
            else
                p.airDensity = density;
        }

        // 空気密度（明示的指定）
        var airDensityNode = node.SelectSingleNode("air_density");
        if (airDensityNode != null)
            p.airDensity = TryParseFloat(airDensityNode.InnerText, p.airDensity);

        // 水中密度（明示的指定）
        var waterDensityNode = node.SelectSingleNode("water_density");
        if (waterDensityNode != null)
            p.waterDensity = TryParseFloat(waterDensityNode.InnerText, p.waterDensity);

        // 動粘度
        var airViscosityNode = node.SelectSingleNode("air_kinematic_viscosity");
        if (airViscosityNode != null)
            p.airKinematicViscosity = TryParseFloat(airViscosityNode.InnerText, p.airKinematicViscosity);

        var waterViscosityNode = node.SelectSingleNode("water_kinematic_viscosity");
        if (waterViscosityNode != null)
            p.waterKinematicViscosity = TryParseFloat(waterViscosityNode.InnerText, p.waterKinematicViscosity);

        // キャビテーション設定
        var cavitationNode = node.SelectSingleNode("enable_cavitation");
        if (cavitationNode != null)
            p.enableCavitation = cavitationNode.InnerText.ToLower() == "true";

        var cavitationThresholdNode = node.SelectSingleNode("cavitation_threshold");
        if (cavitationThresholdNode != null)
            p.cavitationThreshold = TryParseFloat(cavitationThresholdNode.InnerText, p.cavitationThreshold);

        // Blade Element Theory 設定
        var betNode = node.SelectSingleNode("blade_element_theory");
        if (betNode != null)
        {
            var numElementsNode = betNode.SelectSingleNode("num_elements");
            if (numElementsNode != null)
                p.numElements = Mathf.Clamp((int)TryParseFloat(numElementsNode.InnerText, p.numElements), 1, 32);

            var inducedModelNode = betNode.SelectSingleNode("induced_velocity_model");
            if (inducedModelNode != null)
            {
                string modelStr = inducedModelNode.InnerText.ToLower();
                p.inducedVelocityModel = modelStr switch
                {
                    "none" => InducedVelocityModelType.None,
                    "prandtl" => InducedVelocityModelType.Prandtl,
                    "momentum" => InducedVelocityModelType.Momentum,
                    "simplewake" or "simple_wake" => InducedVelocityModelType.SimpleWake,
                    _ => InducedVelocityModelType.Prandtl
                };
            }

            var taperNode = betNode.SelectSingleNode("taper_ratio");
            if (taperNode != null)
                p.taperRatio = TryParseFloat(taperNode.InnerText, p.taperRatio);

            var twistRootNode = betNode.SelectSingleNode("twist_root");
            if (twistRootNode != null)
                p.twistRoot = TryParseFloat(twistRootNode.InnerText, p.twistRoot);

            var twistTipNode = betNode.SelectSingleNode("twist_tip");
            if (twistTipNode != null)
                p.twistTip = TryParseFloat(twistTipNode.InnerText, p.twistTip);

            var sweepNode = betNode.SelectSingleNode("sweep_angle");
            if (sweepNode != null)
                p.sweepAngle = TryParseFloat(sweepNode.InnerText, p.sweepAngle);
        }

        // 非定常効果設定
        var unsteadyNode = node.SelectSingleNode("unsteady_effects");
        if (unsteadyNode != null)
        {
            // enable属性をチェック
            var enableAttr = unsteadyNode.Attributes?["enable"];
            if (enableAttr != null)
                p.enableUnsteadyEffects = enableAttr.Value.ToLower() == "true";

            var addedMassCoeffNode = unsteadyNode.SelectSingleNode("added_mass_coefficient");
            if (addedMassCoeffNode != null)
                p.addedMassCoefficient = TryParseFloat(addedMassCoeffNode.InnerText, p.addedMassCoefficient);

            var enableAddedMassNode = unsteadyNode.SelectSingleNode("enable_added_mass");
            if (enableAddedMassNode != null)
                p.enableAddedMass = enableAddedMassNode.InnerText.ToLower() == "true";

            var enableWagnerNode = unsteadyNode.SelectSingleNode("enable_wagner_lag");
            if (enableWagnerNode != null)
                p.enableWagnerLag = enableWagnerNode.InnerText.ToLower() == "true";

            var wagnerConstNode = unsteadyNode.SelectSingleNode("wagner_time_constant");
            if (wagnerConstNode != null)
                p.wagnerTimeConstant = TryParseFloat(wagnerConstNode.InnerText, p.wagnerTimeConstant);
        }

        return p;
    }

    /// <summary>
    /// AeroSurfaceコンポーネントにパラメータを設定する（リフレクションを使用）
    /// </summary>
    private void SetAeroSurfaceParameters(AeroSurface surface, AeroSurfaceParameters parameters)
    {
        var bindingFlags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
        var surfaceType = typeof(AeroSurface);

        // inlineParameters フィールドを取得して設定
        var inlineParamsField = surfaceType.GetField("inlineParameters", bindingFlags);
        if (inlineParamsField != null)
        {
            inlineParamsField.SetValue(surface, parameters);
        }
        else
        {
            Debug.LogWarning("[Aerodynamics] Could not set inline parameters via reflection");
        }
    }

    /// <summary>
    /// AeroSurfaceの制御面設定を適用する（リフレクションを使用）
    /// </summary>
    private void SetAeroSurfaceControlSettings(AeroSurface surface, XmlNode controlNode)
    {
        var bindingFlags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
        var surfaceType = typeof(AeroSurface);

        // isControlSurface を true に設定
        var isControlField = surfaceType.GetField("isControlSurface", bindingFlags);
        if (isControlField != null)
        {
            isControlField.SetValue(surface, true);
        }

        // inputType を設定
        var inputTypeField = surfaceType.GetField("inputType", bindingFlags);
        if (inputTypeField != null)
        {
            string typeStr = controlNode.Attributes?["type"]?.Value?.ToLower() ?? "none";
            ControlInputType inputType = typeStr switch
            {
                "pitch" => ControlInputType.Pitch,
                "roll" => ControlInputType.Roll,
                "yaw" => ControlInputType.Yaw,
                "flap" => ControlInputType.Flap,
                _ => ControlInputType.None
            };
            inputTypeField.SetValue(surface, inputType);
        }

        // inputMultiplier を設定
        var multiplierField = surfaceType.GetField("inputMultiplier", bindingFlags);
        if (multiplierField != null)
        {
            float multiplier = TryParseFloat(controlNode.Attributes?["multiplier"]?.Value, 1f);
            multiplierField.SetValue(surface, multiplier);
        }

        // invertSpanDirection を設定
        var invertSpanField = surfaceType.GetField("invertSpanDirection", bindingFlags);
        if (invertSpanField != null)
        {
            string invertStr = controlNode.Attributes?["invert_span_direction"]?.Value?.ToLower();
            if (!string.IsNullOrEmpty(invertStr))
            {
                bool invert = invertStr == "true" || invertStr == "1" || invertStr == "yes";
                invertSpanField.SetValue(surface, invert);
            }
        }
    }

    /// <summary>
    /// buoyancy_material の解釈結果。density は比重 (V = m / (1000·density))、
    /// volume 指定があればそちらが優先、fromGeometry ならコライダ形状から計算。
    /// </summary>
    private struct BuoyancySpec
    {
        public float density;
        public float volume;
        public bool hasVolume;
        public bool fromGeometry;
    }

    /// <summary><volume value="0.12"/> または <volume value="auto"/> を解釈する。</summary>
    private static void ParseBuoyancyVolume(XmlNode volumeNode, ref BuoyancySpec spec)
    {
        string value = volumeNode?.Attributes?["value"]?.Value;
        if (string.IsNullOrEmpty(value))
        {
            return;
        }
        if (string.Equals(value.Trim(), "auto", StringComparison.OrdinalIgnoreCase))
        {
            spec.fromGeometry = true;
            spec.hasVolume = false;
            return;
        }
        float parsed = TryParseFloat(value, -1f);
        if (parsed > 0f)
        {
            spec.volume = parsed;
            spec.hasVolume = true;
            spec.fromGeometry = false;
        }
        else
        {
            Debug.LogWarning($"[Buoyancy] invalid <volume value=\"{value}\"/>; expected a positive number or \"auto\"");
        }
    }

    private static float TryParseFloat(string value)
    {
        return float.TryParse(value, out float result) ? result : 0f;
    }

    private static float TryParseFloat(string value, float defaultValue)
    {
        return float.TryParse(value, out float result) ? result : defaultValue;
    }

    private static Vector3 ParseVector3Attribute(XmlNode node, string attributeName, Vector3 defaultValue)
    {
        if (node?.Attributes?[attributeName] == null)
        {
            return defaultValue;
        }
        return ParseVector3(node.Attributes[attributeName].Value, defaultValue);
    }

    private static Vector3 ParseVector3(string value, Vector3 defaultValue)
    {
        if (string.IsNullOrWhiteSpace(value))
        {
            return defaultValue;
        }

        string[] parts = value.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length < 3)
        {
            return defaultValue;
        }

        float x = TryParseFloat(parts[0], defaultValue.x);
        float y = TryParseFloat(parts[1], defaultValue.y);
        float z = TryParseFloat(parts[2], defaultValue.z);
        return new Vector3(-y, z, x);
    }

    /// <summary>
    /// スポーンするエンティティの名前を決める。
    /// </summary>
    /// <remarks>
    /// 仕様 (SpawnEntity.srv) では、要求名が空ならリソース側の名前 (URDF の
    /// robot 名) を使う。決まった名前が既存エンティティと衝突する場合、
    /// allow_renaming が false なら失敗、true なら連番を足して一意にする。
    ///
    /// 名前は topic 名の一部になるため、既存の launch を壊さないよう
    /// 「要求名が空なら URDF 名」という優先順位は仕様どおり守る
    /// (simulation_ros2_utils の robot_name の既定値も空文字にしてある)。
    /// </remarks>
    private bool TryResolveEntityName(string requestedName, string resourceName, bool allowRenaming, out string resolved)
    {
        string desired = string.IsNullOrEmpty(requestedName) ? resourceName : requestedName;
        resolved = desired;

        if (string.IsNullOrEmpty(desired))
        {
            return false;
        }
        if (!IsEntityNameTaken(desired))
        {
            return true;
        }
        if (!allowRenaming)
        {
            return false;
        }
        for (int i = 1; i < 1000; i++)
        {
            string candidate = desired + "_" + i;
            if (!IsEntityNameTaken(candidate))
            {
                resolved = candidate;
                return true;
            }
        }
        return false;
    }

    private bool IsEntityNameTaken(string name)
    {
        foreach (GameObject entity in m_EntityList)
        {
            if (entity != null && entity.name == name)
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>
    /// publisher 登録したトピックを Entity に紐づけて控える。引数の topic をそのまま返すので
    /// <c>pub.topicName = TrackPublishedTopic(name, "/foo");</c> の形で代入に挟んで使う。
    /// </summary>
    /// <summary>
    /// SpawnEntity の entity_namespace をトピック名へ適用する。
    /// </summary>
    /// <remarks>
    /// 仕様は「そのエンティティのインターフェースをすべてこの名前空間の下に置く」。
    /// URDF の ros2_control に書かれたトピック名 (/diffbot/joint_states など) は
    /// リソース側で固定なので、同じ URDF から 2 体スポーンすると名前空間なしでは
    /// トピックが衝突する。空文字なら何もしないので、既存の呼び出しには影響しない。
    /// </remarks>
    private static string ApplyNamespace(string entityNamespace, string topic)
    {
        if (string.IsNullOrEmpty(entityNamespace) || string.IsNullOrEmpty(topic))
        {
            return topic;
        }
        string ns = entityNamespace.Trim('/');
        if (ns.Length == 0)
        {
            return topic;
        }
        return "/" + ns + (topic.StartsWith("/") ? topic : "/" + topic);
    }

    private string TrackPublishedTopic(string entityName, string entityNamespace, string topic)
    {
        topic = ApplyNamespace(entityNamespace, topic);
        if (string.IsNullOrEmpty(topic))
        {
            return topic;
        }

        List<string> topics;
        if (!m_EntityPublishedTopics.TryGetValue(entityName, out topics))
        {
            topics = new List<string>();
            m_EntityPublishedTopics[entityName] = topics;
        }
        topics.Add(topic);

        int count;
        m_PublishedTopicRefCount.TryGetValue(topic, out count);
        m_PublishedTopicRefCount[topic] = count + 1;

        return topic;
    }

    /// <summary>
    /// Entity が使っていた publisher 登録を解除する。他の Entity がまだ同じトピックへ
    /// publish している場合は参照数を減らすだけで、実際の解除は最後の 1 つが消えたとき。
    /// </summary>
    private void ReleasePublishedTopics(string entityName)
    {
        List<string> topics;
        if (!m_EntityPublishedTopics.TryGetValue(entityName, out topics))
        {
            return;
        }
        m_EntityPublishedTopics.Remove(entityName);

        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        foreach (string topic in topics)
        {
            int count;
            if (!m_PublishedTopicRefCount.TryGetValue(topic, out count))
            {
                continue;
            }
            count--;
            if (count > 0)
            {
                m_PublishedTopicRefCount[topic] = count;
                continue;
            }
            m_PublishedTopicRefCount.Remove(topic);
            // __remove_publisher をエンドポイントへ送る。エンドポイント側の対応が要る
            // (JointStateSub.DetachFromRos の注記を参照)。
            ros.UnregisterPublisher(topic);
        }
    }

    /// <summary>
    /// 配下の ArticulationBody の関節状態を URDF ゼロ姿勢・速度ゼロへ戻す。
    /// </summary>
    /// <remarks>
    /// スポーン直後と reset_simulation (SCOPE_STATE) の両方から呼ぶ。
    /// 位置・速度・関節力だけでなく xDrive の目標値も戻さないと、リセット直後に
    /// 「最後に受け取った指令」へ向かって動き出してしまい、開始時の状態にならない。
    /// </remarks>
    private void ResetArticulationState(GameObject root)
    {
        // effort 指令は「次の指令が来るまで保持」なので、リセット時に明示的に
        // 破棄する。これをしないと jointForce をゼロにしても次の FixedUpdate で
        // 保持中のトルクが書き戻される。
        JointStateSub sub = root.GetComponent<JointStateSub>();
        if (sub != null)
        {
            sub.ResetCommands();
        }

        // 速度フィードバックは位置差分から作っているので、関節位置を書き換える
        // 前に基準を無効化し、リセット直後の偽速度スパイクを防ぐ。
        JointStatePub pub = root.GetComponent<JointStatePub>();
        if (pub != null)
        {
            pub.ResetFeedback();
        }
        // step_and_observe の速度差分も同じ理由で基準を捨てる。
        ForgetStepObserveBaseline(root);

        // 外乱 (apply_link_wrench) の残りも同じ理由で破棄する。
        ClearActiveWrenches(root);

        foreach (GameObject abObject in FindArticulationBodyObjectsInChildren(root))
        {
            ArticulationBody ab = abObject.GetComponent<ArticulationBody>();
            if (ab == null)
                continue;

            ab.linearVelocity = Vector3.zero;
            ab.angularVelocity = Vector3.zero;

            int dof = ab.dofCount;
            if (dof > 0)
            {
                var jp = ab.jointPosition;
                var jv = ab.jointVelocity;
                var jf = ab.jointForce;
                for (int d = 0; d < dof; d++)
                {
                    jp[d] = 0f;
                    jv[d] = 0f;
                    jf[d] = 0f;
                }
                ab.jointPosition = jp;
                ab.jointVelocity = jv;
                ab.jointForce = jf;

                // 駆動目標も初期状態 (停止・原点) に戻す。ここを残すと関節を
                // ゼロにした次の物理ステップで元の指令位置へ飛び戻る。
                ArticulationDrive drive = ab.xDrive;
                drive.target = 0f;
                drive.targetVelocity = 0f;
                ab.xDrive = drive;
            }

            // サーボモデルはロータ角や伝達ばねのたわみを内部に持つ。関節をゼロに
            // した「後」で戻さないと、巻き上がったトルクが直後に解放される。
            ServoJointModel servo = abObject.GetComponent<ServoJointModel>();
            if (servo != null)
            {
                servo.ResetState();
            }
        }
    }

    private void ResetAllEntitiesState()
    {
        // 衝突記録は「状態」の一部としてここで消す。動く障害物 (WaypointMover)
        // も開始位置へ戻す — 戻さないとリセット後の再テストで軌道の位相がずれる。
        ClearContactRecords();
        foreach (WaypointMover mover in FindObjectsByType<WaypointMover>(FindObjectsSortMode.None))
        {
            mover.ResetMotion();
        }

        foreach (GameObject entity in m_EntityList)
        {
            if (entity == null)
                continue;

            // スポーン時に記録した初期姿勢。エンティティ名をキーにしているので、
            // 取り出せない場合は現在の姿勢を維持して関節だけ戻す。
            Vector3 initialPosition;
            Quaternion initialRotation;
            bool hasPosition = m_EntityInitialPose.TryGetValue(entity.name, out initialPosition);
            bool hasRotation = m_EntityInitialRotation.TryGetValue(entity.name, out initialRotation);
            if (!hasPosition || !hasRotation)
            {
                Debug.LogWarning($"[ResetSimulation] '{entity.name}' の初期姿勢が記録されていない。関節状態のみ戻す");
                initialPosition = entity.transform.position;
                initialRotation = entity.transform.rotation;
            }

            // 関節状態を先に戻す。ルートをテレポートしてから関節をゼロにすると、
            // その 1 ステップ分だけ関節が動いた状態でソルバが回る。
            ResetArticulationState(entity);

            PlaceEntityRootBodies(entity, initialPosition, initialRotation, true);
        }
    }

    /// <summary>
    /// Entity を 1 体デスポーンする。m_EntityList からの除去は呼び出し側の責任。
    /// </summary>
    /// <remarks>
    /// delete_entity と DespawnAllEntities の共通実装。
    /// </remarks>
    private void DespawnEntity(GameObject entity)
    {
        if (entity == null)
            return;

        // まず非アクティブにして、この Entity 配下の Update / FixedUpdate を止める。
        // Destroy はフレーム終端まで遅延されるので、これをやらないと
        // UnitySensors の RosMsgPublisher.Update() が「未登録なら登録する」
        // 遅延登録を行い、下で解除した publisher をその場で登録し直してしまう。
        entity.SetActive(false);

        // Destroy より前に ROS の受信経路から切り離す。Unity の Destroy は
        // フレーム終端まで遅延されるため、OnDestroy 任せにすると破棄済みの
        // コールバックが 1 フレーム分生き残って例外を投げ、同じトピックの
        // 後続コールバック (再スポーンしたロボット) まで止めてしまう。
        foreach (JointStateSub sub in entity.GetComponentsInChildren<JointStateSub>(true))
        {
            sub.DetachFromRos();
        }
        foreach (LinkThruster thruster in entity.GetComponentsInChildren<LinkThruster>(true))
        {
            thruster.DetachFromRos();
        }
        foreach (BodyTwistDrive drive in entity.GetComponentsInChildren<BodyTwistDrive>(true))
        {
            drive.DetachFromRos();
        }
        // publisher 側も解除する。こちらは購読と違いコンポーネントに解除 API が無い
        // (センサ系は UnitySensors のクラス) ため、スポーン時に控えたトピック名で外す。
        ReleasePublishedTopics(entity.name);

        m_EntityInitialPose.Remove(entity.name);
        m_EntityInitialRotation.Remove(entity.name);
        m_EntityInfo.Remove(entity.name);
        m_EntityMotion.Remove(entity.name);

        GameObject.Destroy(entity);
    }

    private void DespawnAllEntities()
    {
        foreach (GameObject entity in m_EntityList)
        {
            DespawnEntity(entity);
        }
        m_EntityList.Clear();
        m_EntityInitialPose.Clear();
        m_EntityInitialRotation.Clear();
        m_EntityInfo.Clear();
        m_EntityMotion.Clear();
    }
}
