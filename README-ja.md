# Unity_ROS2_ロボットシミュレータ
[English](README.md) | 日本語

Unity をベースとした ROS2（Robot Operating System 2）と連携するロボットシミュレータです。ロボティクスのシミュレーションと開発のための高精細な視覚環境を提供します。

## 概要
このプロジェクトは、ROS2 通信機能を備えた Unity でのロボットシミュレーションを可能にし、物理的なハードウェアへの展開前に現実的な仮想環境でロボットアルゴリズムをテストすることができます。

一般的な2輪移動ロボットのサンプルプロジェクトは[ここ](https://github.com/REACT-ROBOT/Unity_ROS2_sample)にあります。

## 特徴
- Unity の物理エンジンによるリアルな物理シミュレーション
- 標準的なロボティクス通信のための ROS2 統合
- 様々なロボットモデルとセンサータイプのサポート
- 異なるテストシナリオのためのカスタマイズ可能な環境

## 必要条件
- Unity 6000.3.21f1 (検証済み)。6000.0.47f1 LTS 以降で動作します
- ROS 2 Humble (Ubuntu 22.04) または Jazzy (Ubuntu 24.04) — どちらも検証済み
- [ROS-TCP-Connector (hijimasa fork)](https://github.com/hijimasa/ROS-TCP-Connector) — publisher の登録解除 API と `TcpClient.NoDelay` の修正が必要 (Unity 実装サービスの往復が無しで 48 ms、有りで 10 ms)
- [ROS-TCP-Endpoint (hijimasa fork)](https://github.com/hijimasa/ROS-TCP-Endpoint) — **本家は不可**。`__remove_subscriber` が未実装で、受け取ると TCP 接続ごと落ちます
- [URDF-Importer](https://github.com/Unity-Technologies/URDF-Importer)
- [UnitySensors](https://github.com/Field-Robotics-Japan/UnitySensors)
- [UnitySensorsROS](https://github.com/Field-Robotics-Japan/UnitySensors)
注: 現在、UnitySensors と UnitySensorsROS は修正版を使用しています。

## インストール
1. このリポジトリをクローンします
2. Unity でプロジェクトを開きます
3. (任意) アプリケーションをビルドします

## 使用方法
1. ビルドしたアプリケーションまたは Editor からプロジェクトを実行します

2. 以下のコマンドで TCP Connector を実行します
   ```bash
   ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0
   ```

3. ロボットモデルとセンサーを設定します
   ```bash
   ros2 service call /spawn_entity simulation_interfaces/srv/SpawnEntity "{ name: '<YOURROBOTNAME>', allow_renaming: false, entity_resource: { uri: 'file:///your/urdf/path/robot.urdf', resource_string: '' }, entity_namespace: '', initial_pose: { header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' }, pose: { position: { x: 0.0, y: 0.0, z: 0.0 }, orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 } } } }"
   ```

4. シミュレーションを開始します
   ```bash
   ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState "{ state: { state: 1 } }"
   ```

注: これらのサービスは [simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) **2.1.0** に基づいています。
2.0.0 で `uri` と `resource_string` が `Resource` メッセージ (`entity_resource`) にまとめられているので、
それ以前の書き方とは互換性がありません。

対応しているサービスは `get_simulator_features` で確認できます。

```bash
ros2 service call /get_simulator_features simulation_interfaces/srv/GetSimulatorFeatures "{}"
```

複数体を一度に生成する場合は `spawn_entities` を使います (`spawn_entity` は 2.0.0 で deprecated)。
同じ URDF から複数体出すときは、URDF に書かれたトピック名が衝突するため `entity_namespace` を
指定してください。

### GUI からロボットをスポーンする

ROS を使わずにロボットを出すこともできます。サイドバーの**メッシュファイルボタン**は
メッシュ形式に加えて `.urdf` も受け付けます。メッシュを選べば景観オブジェクト、URDF を
選べば `/spawn_entity` と同じ経路を通ってロボットがスポーンされます。生成されたロボットは
通常のエンティティです: `get_entities` に載り、`/joint_states` などのロボット単位の
トピックを publish し、`delete_entity` で消せて、`reset_simulation` の `SCOPE_SPAWNED` で
デスポーンされます。エンティティ名はファイル名由来 (衝突時は `_1`, `_2`, … を付加) で、
名前空間は付きません。位置は原点から ROS x 方向へ 1 m 刻みで探した最初の空き地点の
地面上です。`.xacro` は非対応なので、先に展開してください
(`ros2 run xacro xacro robot.urdf.xacro > robot.urdf`)。サービスと同じく、ロボットの
スポーンにはワールドがロード済みである必要があります。URDF の隣で解決できない
`package://` のメッシュ参照は `simulation_resources.json` の探索パスから解決されます。
失敗の理由はログに出ます。

### エンティティ一覧と関節スライダ

画面右下のボタン列 (追加/保存/読込ボタンの並び) にあるロボットアイコンのボタンで
右端のパネルがスライドして開き、スポーン済みのエンティティが一覧されます
(`get_entities` と同じ内容で、約 1 秒ごとに更新)。エンティティを選ぶと可動関節ごとに
スライダが出ます (revolute/prismatic は URDF のリミット範囲、continuous は -180…180 度
表示)。ラベルには関節名と現在位置が出ます。スライダを動かすと `/joint_command` の指令と
同じ経路 (ドライブ目標、サーボモデル指定時はモデル経由) で関節に指令が入るため、手動
スライダと ROS 指令は同じ書き込み先を取り合い、後から書いたほうが勝ちます。ドラッグして
いない間はスライダが実際の関節位置に追従するので、外部からの指令による動きも見えます。

### センサ可視化

関節スライダの下に、選択中のロボットの可視化できるセンサ出力が On/Off ボタン付きで
並びます。点群系の出力 (LiDAR スキャン、深度・RGBD カメラの点群) は UnitySensors 同梱の
ビジュアライザで 3D ビューに重畳表示され、カメラ系の出力 (RGB/魚眼/パノラマ画像、RGBD の
カラー) はパネル内のライブプレビューとして表示されます。点群の重畳はパネルを閉じたり
別のエンティティを選んでも表示されたままです (再選択するとボタン状態が復元されます)。
画像プレビューは表示先がパネル内なので、パネルと一緒に閉じます。重畳はセンサカメラが
描画しない専用レイヤーに描くため、ROS へ配信される画像には何を可視化しても影響しません。
深度カメラの生の深度画像はプレビュー対象外です (メートル単位の float テクスチャのため
白飛びして見えません) — 代わりに点群を使ってください。デバッグ用に、環境変数
`SIM_AUTO_SENSOR_VIZ=N` (N ≥ 1) を付けて起動すると最初にスポーンされたエンティティを
自動選択して全可視化を ON にし、OFF→ON の切り替えを N 回繰り返します (最後は ON のまま)。
取り付け/解除の経路をヘッドレスで通すための入り口です。

srv で定義されている 22 サービスすべてに対応しています (エンティティの取得・変更・削除、
`step_simulation`、ワールドの読み込みを含みます)。各サービスの解釈、ワールドをシーン JSON に
対応づけている理由、`get_spawnables` や名前付き姿勢の設定ファイル `simulation_resources.json`
については [docs/Simulation-Interfaces-Services-ja.md](docs/Simulation-Interfaces-Services-ja.md)
を参照してください。

### SDF ワールド

`load_world` と GUI のロードボタンは Gazebo の SDF ワールドファイル (`.sdf` / `.world`)
も受け付けます。**静的なサブセット**がシーン JSON と同じ景観へ変換されます:
モデル (box/cylinder/sphere/plane/mesh の geometry、Z-up からの pose 合成・変換、
diffuse 色)、`model://` URI の `<include>` (ワールドファイルのディレクトリ → 隣の
`models/` → `simulation_resources.json` の検索パス → `GZ_SIM_RESOURCE_PATH` /
`GAZEBO_MODEL_PATH` の順で解決)、ライトに対応します。STL メッシュは ROS/Gazebo 慣習の
Z-up のまま扱います。すべて静的な景観として配置され、動的モデル・ジョイント・actor・
physics 設定・plugin は読み飛ばして応答に報告します。`get_available_worlds` は
`world_paths` の `.sdf` / `.world` もシーン JSON と並べて列挙します。詳細は
[docs/Simulation-Interfaces-Services-ja.md](docs/Simulation-Interfaces-Services-ja.md)
を参照してください。

## シミュレーション時刻

シミュレーション時刻は `/clock` (`rosgraph_msgs/msg/Clock`、最大 100 Hz。実際の周期は
アプリのフレームレート — 起動時 10 FPS、UI から変更可 — で頭打ちになります) で配信されるので、
`use_sim_time` を付けて起動した ROS 2 ノードはシミュレータの時計に従います。停止中・一時
停止中も配信は止まらず、Gazebo と同じく値が凍結するだけです。`reset_simulation` を
`SCOPE_TIME` で呼ぶと時刻はゼロに戻ります。ここから配信されるメッセージのスタンプ
(`/joint_states`、`/ground_truth`、`/tf`) もすべて同じ時計から取っています。

## ヘッドレスモード (CI・強化学習)

ビルドしたプレイヤーはディスプレイ無しで実行できます:

```bash
./Unity_ROS2_Robot_Simulator.x86_64 -batchmode -nographics
```

サービスと物理まわりはすべてヘッドレスで動作します: simulation_interfaces の全サービスと
`simulate_steps` アクション、`/clock`、関節の状態/指令、ground truth と TF、そして
レイキャスト系のセンサ — LiDAR、深度カメラ (深度画像は CPU で生成されるため GPU 不要)、
接触、GNSS、IMU。レンダリングに依存するセンサ (`camera`, `wideanglecamera`,
`panoramiccamera`, `rgbd_camera`) はグラフィックスデバイス無しでは動かせないため、
スポーン時に警告を出してスキップされます (トピック自体が現れません)。GUI の点群重畳も
使えません。GPU とディスプレイサーバ (Xvfb などの仮想ディスプレイでも可) があるマシンでは
`-batchmode` だけを付けて起動すると、ウィンドウは出ませんがレンダリングは動くので、
カメラセンサもそのまま使えます。

ペーシングは `simulation_resources.json` (`SIMULATION_RESOURCES_CONFIG`) で指定します:

```json
{ "settings": { "physics_hz": 100, "target_fps": 500, "time_scale": 10 } }
```

- `target_fps` は描画の既定 10 FPS を引き上げます (再生中の意味は `step_pacing` を参照)。
- `step_pacing` (既定 `catch_up`、ほかに `slow_down`、`off`。環境変数 `SIM_STEP_PACING`、
  サイドバーの `Step Pacing` ボタンでも指定可) — 再生中、1 フレームに物理 1 ステップを、
  実時間の `1 / physics_hz / time_scale` ごとに始めます。`joint_states`・センサ・指令の
  反映が等間隔に並びます。フレームが間に合わないときは、次のフレームで複数ステップ回して
  実時間を守る (`catch_up`) か、1 フレーム 1 ステップを守ってシミュレーション時刻が遅れます
  (`slow_down`)。`off` は v1.5.0 までの挙動です。詳細は
  [docs/Simulation-Interfaces-Services-ja.md](docs/Simulation-Interfaces-Services-ja.md)。
- `time_scale` (0.1〜100) は `PLAYING` とステップ実行の両方で、壁時計に対する
  シミュレーション時間の倍率を変えます。物理は変わらず `1/physics_hz` 刻みで進むため、
  `step_simulation` の意味は変わりません — 壁時計上の速度だけが変わります。強化学習では
  一時停止して `step_simulation` / `simulate_steps` で回すのが基本で、上の設定なら
  実時間の 10 倍程度でステップできます (CPU 性能次第)。
- `camera` (任意) は起動時の GUI カメラの位置を ROS 世界座標で指定します
  (`{ "camera": { "position": [x, y, z], "look_at": [x, y, z] } }`)。デモや録画で
  決まった構図が欲しいときに使います。その後もマウスで動かせます。
- 録画: `SIM_RECORD_DIR=<dir>` を付けて起動すると、描画した各フレームを
  `frame_000000.jpg`, … として書き出します (`SIM_RECORD_FPS` 既定 30、`SIM_RECORD_QUALITY`
  既定 85)。ウィンドウ付きでも `-batchmode` 単独でも動きますが `-nographics` では動きません。
  `ffmpeg -framerate 30 -i <dir>/frame_%06d.jpg -c:v libx264 -pix_fmt yuv420p out.mp4` で
  動画にします。WSLg やリモートデスクトップのように X の画面を掴んでも絵が取れない環境で
  動画を残す手段です。

### 制御 1 周期を 1 往復で: `step_and_observe`

学習ループは毎周期「関節指令を送る → 物理を進める → 関節状態を読む」を繰り返す。
トピック経由だと往復が 3 本になり、読んだ状態がどのステップの結果かも配信の
タイミング次第になる。`step_and_observe`
(`simulation_extra_interfaces/srv/StepAndObserve`) はこの 3 つを 1 回のサービス呼び出しにまとめる:

```
entity: ServoDemo            # スポーン済みエンティティ名
steps: 2                     # 進める物理ステップ数 (0 = 観測のみ)
command: { name: [ideal_joint, cheap_joint], position: [0.5, 0.5] }   # 任意
---
result, error_message
joint_states                 # ステップ後のエンティティ全関節
sim_time                     # シミュレーション時刻 [s]
```

`step_simulation` と同じく一時停止中にだけ使える。指令は `joint_command` トピックと同じ
規則 (名前で照合、ドライブ/サーボモデルには position/velocity、effort モードの関節には effort)。
応答の velocity は進めた時間幅での位置差分で、`joint_states` と同じ流儀。スポーン直後と
`reset_simulation` 直後の最初の呼び出しでは 0 になる。ほかは何も変わらない:
`joint_states` トピックは従来どおりの周期で配信され、`step_simulation` / `simulate_steps` も
そのまま。

適合性テスト (下記) は `--headless` を付けると `-batchmode -nographics` で
シミュレータを起動するので、ディスプレイの無いマシンでもそのまま実行できます。

## サービスの動作確認

上記のサービス群が仕様どおりに動くかを、実際に動いているシミュレータへ接続して自動検証する
適合性テストを用意しています。とくに `reset_simulation` の前後で状態が初期化され、
リセット後も指令を受け付け続けるかを確認できます。

```bash
# Unity_ROS2_sample のコンテナ内で
cd ~/colcon_ws && ./scripts/service_conformance_test.sh
```

詳細は [docs/Service-Conformance-Test-ja.md](docs/Service-Conformance-Test-ja.md) を参照してください。

## テストシナリオの書き方 (pytest)

[simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils)
リポジトリ (サンプルワークスペースのサブモジュール) に、シミュレータのサービス群を pytest から使う
`sim_test_utils` プラグインがあります (シミュレータ+エンドポイントの起動が前提):

```python
def test_avoidance(sim):                       # sim フィクスチャが接続と後始末を担う
    sim.spawn("box", urdf=BOX_URDF, pose=(0, 0, 1))
    sim.play(); sim.pause()
    sim.step(50)                               # PAUSED + step_simulation で決定論的
    assert sim.position("box")[2] < 1.0
    sim.apply_wrench("box", force=(0, 0, 30), duration=0.5)   # 外乱注入
    assert not sim.collided("box")             # 衝突記録 (床は既定で除外)
```

`colcon build --packages-select simulation_extra_interfaces sim_test_utils` で
ビルドし、エンドポイントを再起動 (サービスは Unity 接続時に登録される) してから
`python3 -m pytest src/simulation_ros2_utils/sim_test_utils/examples -v` を実行します。フィクスチャは
テストごとにスポーンしたエンティティの削除・停止・時刻リセットを行います。
再現性が要るテストは一時停止中にスポーンし、`sim.step()` だけで進めてください。

## 外乱注入

カスタムサービス `/apply_link_wrench`
(`simulation_extra_interfaces/srv/ApplyLinkWrench`) は、リンクの重心へ一定の
レンチを印加します。突風・衝撃・押されに対するロバスト性テスト用です:

- `entity` / `link` (`link` が空ならベースリンク)
- `wrench`: **ワールド座標系 (ROS 軸)** の力 [N] とトルク [N·m]
- `duration`: シミュレーション秒。`0` はちょうど 1 物理ステップ。物理ステップ数で
  数えるので、`time_scale` や `step_simulation` の下でも同じ振る舞いになります。

複数回呼ぶと重なって効きます。`reset_simulation` で有効中のレンチは消えます。
`simulation_interfaces` の外のサービスなので `get_simulator_features` には
載りません。`set_entity_state` が意図的に対応しない「加速度を与える」操作の
実用的な代替でもあります。

## 衝突の監視

スポーンした全エンティティの全リンクが監視され、カスタムサービス
`/get_contact_events` (`simulation_extra_interfaces/srv/GetContactEvents`) が
(エンティティ, リンク, 相手) ごとの集計 — 接触回数・初回/最終シミュ時刻・最大力積 —
を返します。相手名は他のエンティティ名、または景観オブジェクト名 (組み込みの床は
`Plane`) です。車輪の接地など期待どおりの接触は呼び出し側が名前で除外します
(`sim_test_utils` の `sim.collided("robot")` は既定で床を無視)。記録は
`reset_simulation` (SCOPE_STATE) かサービスの `clear` フラグで消えます。

## 動く障害物

景観オブジェクトをウェイポイント経路でキネマティックに巡回させられます。
ロボットを押し、接触イベントも発生し、pause / `step_simulation` / `time_scale`
がそのまま効くので、回避シナリオを決定論的に書けます。宣言方法は 2 つ:

- シーン JSON: 任意のオブジェクトに `motion` 要素 —
  `{"speed": 1.0, "loop": "loop"|"pingpong", "useTimes": false, "waypoints":
  [{"position": [x,y,z], "yawDeg": 0, "time": 0}, ...]}` (シーン JSON の他の
  要素と同じ Unity 座標。`useTimes` なら speed の代わりに各 waypoint の
  `time` で進行)。
- SDF ワールド: `<link>` の形状と `<script><trajectory>` を持つ `<actor>` —
  ウェイポイントの時刻と姿勢を補間し、`<loop>` を尊重します (スケルタル
  アニメーション (skin) は未対応。最初の visual 形状が軌道へ追従)。

`reset_simulation` (SCOPE_STATE) で動く障害物は開始ウェイポイントへ戻るので、
テストを繰り返しても位相がずれません。

## URDF の拡張要素

摩擦係数は URDF の独自要素 `<collision_material>` で設定します。同じ要素の
`<sensor_only/>` で collision 形状をトリガ (LiDAR には映るがロボットを押し返さない。
雑草・草むら用) にできます。書き方、`combine` の落とし穴、sensor_only の決まり、
速度を上げたときに滑る理由と実測値は
[docs/URDF-Collision-Material-ja.md](docs/URDF-Collision-Material-ja.md) にまとめてあります。

AGV 用の磁気誘導 (ライン) センサと、それが追う磁気テープは
[docs/Magnetic-Guide-Sensor-ja.md](docs/Magnetic-Guide-Sensor-ja.md) にまとめてあります
(`<sensor type="magnetic_guide">`、`<magnetic_tape polarity="track|marker"/>`)。

GNSS 受信機は他のセンサ (imu, lidar, camera, contact など) と同様に `<simulation>` 内で
宣言します:

```xml
<simulation>
  <sensor type="gnss" name="gnss_link">
    <update_rate>10</update_rate>
    <origin_latitude>35.681236</origin_latitude>   <!-- 省略可; 度 -->
    <origin_longitude>139.767125</origin_longitude><!-- 省略可; 度 -->
    <origin_altitude>0.0</origin_altitude>         <!-- 省略可; メートル -->
  </sensor>
</simulation>
```

`origin_*` 要素は Unity ワールド原点を地球上のどこに置くかを指定します。測地原点はシーン
全体で 1 つを全ロボットで共有し、GNSS センサを宣言して最初にスポーンしたロボットの指定が
優先されます (後から別の原点を指定すると警告を出して既存の原点を使います)。測位結果は
`sensor_msgs/NavSatFix` として `/<ロボット名>/<リンク名>/fix` に配信されます。

### 関節の指令モード (effort 制御)

関節指令はロボットの指令トピック (`<ros2_control><hardware>` の
`joint_commands_topic`、既定 `/joint_command`。状態トピックと同名にしてはいけません:
コネクタは publish したメッセージをプロセス内の購読者にも配るので自分の状態が指令になります)
に `sensor_msgs/JointState` で届きます。既定では PD ドライブ
駆動で、`position[]` が目標位置、`velocity[]` が目標速度になります。

`<ros2_control><joint>` に `<command_interface name="effort"/>` を宣言した関節
(position/velocity の宣言なし) は**トルク制御**に切り替わります: PD ドライブは
無効化され、指令メッセージの `effort[]` がそのまま関節の一般化力 (N·m、直動は N)
として毎物理ステップ適用されます。次の指令が来るまで保持されます。値は URDF の
`<limit effort>` と、あれば command_interface の `<param name="max">` でクランプ
されます。`reset_simulation` で保持トルクはゼロに戻ります。配信される joint_states
の `effort[]` は適用中のトルクを返します (PD 駆動の関節は従来どおりドライブ力)。
effort 関節の `<servo_model>` は警告して無視され、GUI のスライダは現在位置の
表示専用になります。

また、URDF の `<limit velocity>` が全関節の PhysX 関節速度上限へ反映されるように
なりました。未反映だと PhysX 既定値 (約 12.6 rad/s) が高速な車輪やトルク駆動の
関節を黙って頭打ちにします。

`<ros2_control><hardware><param name="command_timeout">0.5</param>` で、実機モータ
ドライバの通信途絶ウォッチドッグを再現できます。`/joint_command` が指定秒数
途絶すると速度目標と保持トルクをゼロへ落とし (位置目標はサーボ同様保持)、指令が
再開すれば復帰します。既定は無効で、従来どおり最終指令を保持し続けます。

### 関節状態と ground_truth の publisher

関節状態の publisher/subscriber は `<ros2_control>` を持つ URDF にだけ付きます。
ground_truth (`geometry_msgs/PoseStamped` と `/tf`) の publisher は、さらに
`<ros2_control><hardware>` に `ground_truth_topic` を書いたときにだけ付きます。

```xml
<ros2_control name="${name}" type="system">
  <hardware>
    <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
    <param name="joint_commands_topic">/${name}/joint_command</param>
    <param name="joint_states_topic">/${name}/joint_states</param>
    <param name="ground_truth_topic">/${name}/ground_truth</param>
  </hardware>
  ...
</ros2_control>
```

投擲物や小道具のように `<ros2_control>` を持たない URDF には publisher が付きません。
以前は URDF の中身に関わらず無条件に付けていましたが、既定のトピック名は実体を
またいで共通なので、そうした実体を多数スポーンすると全部が同じ `/ground_truth`・
`/tf`・`/joint_states` へ publish し、ROS-TCP の送信キュー (トピックごと) を埋めて
ロボット側の状態まで巻き添えで捨てられていました (実測: 20 個で毎秒 1400 件超の
ドロップ)。

`ground_truth_topic` の指定は名前空間の衝突を避けるためでもあります。省略時の
既定名は全ロボット共通なので、複数体を同時にスポーンすると同じトピックに乗ります。
ロボット名で分けてください。

## シミュレータのモジュールを流用する (UPM パッケージ)

物理と読み込みのモジュールは `Packages/` 配下の埋め込み UPM パッケージになっているので、
別の Unity プロジェクトからコードをコピーせずに参照できます。参照側の
`Packages/manifest.json` にコミットを固定して書きます:

```json
"com.react-robot.servo-model":     "https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator.git?path=/Packages/ServoModel#<commit>",
"com.react-robot.sdf-world":       "https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator.git?path=/Packages/SdfWorld#<commit>",
"com.react-robot.urdf-properties": "https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator.git?path=/Packages/UrdfProperties#<commit>",
"com.react-robot.hydrodynamics":   "https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator.git?path=/Packages/Hydrodynamics#<commit>",
"com.react-robot.aerodynamics":    "https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator.git?path=/Packages/Aerodynamics#<commit>"
```

| パッケージ | 内容 | 同じ manifest に必要なもの |
|---|---|---|
| `com.react-robot.servo-model` | `ServoJointModel` (摩擦・バックラッシ・伝達系) | - |
| `com.react-robot.sdf-world` | `SdfWorldImporter` | - |
| `com.react-robot.urdf-properties` | `CollisionMaterialApplier` (URDF 拡張要素) | UnitySensors (hijimasa fork) |
| `com.react-robot.hydrodynamics` | `HydrodynamicFloatingObject` | NaughtyWaterBuoyancy (hijimasa fork) |
| `com.react-robot.aerodynamics` | `AeroSurface`、翼素理論プロペラ | `com.react-robot.hydrodynamics` |

git 依存は `package.json` の中に書けないため、[必要条件](#必要条件) にある fork 群は
参照側の manifest に手で追加してください。手元で同時に開発する場合は、このリポジトリを
参照側の隣に clone して、git URL の代わりに
`file:../Unity_ROS2_Robot_Simulator/Packages/ServoModel` と書けます。

各パッケージの Play Mode テストは `Tests/Runtime` に同梱しており、このプロジェクトの
`testables` に登録してあるので Test Runner には従来どおり表示されます。

## 既知の制約

意図的に保留にしている項目と、設計として受け入れている制約は
[docs/Known-Limitations-ja.md](docs/Known-Limitations-ja.md) にまとめてあります。
「なぜそうなっているのか」と「着手するなら何を決める必要があるか」を書いてあるので、
気になる挙動に当たったらまずここを見てください。

## ライセンス
このプロジェクトは Apache 2.0 ライセンスの下で提供されています - 詳細はライセンスファイルをご覧ください。

## 謝辞

本プロジェクトの開発にあたり、以下のオープンソースプロジェクトに感謝します。

* **[dbrizov/NaughtyWaterBuoyancy](https://github.com/dbrizov/NaughtyWaterBuoyancy)**：オブジェクトの**浮力計算**に利用しています。 
* **[MARUSimulator/marus-core](https://github.com/MARUSimulator/marus-core)**：浮力以外の**水力学パラメータを適用する設計・実装方法**の参考にさせていただきました。
* **[gasgiant/Aircraft-Physics](https://github.com/gasgiant/Aircraft-Physics)**：**空力学パラメータを適用する設計・実装方法**の参考にさせていただきました。
