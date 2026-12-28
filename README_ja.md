<a name="readme-top"></a>

[EN](README.md) | [JA](README_ja.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# SOBITS TELEOP

<!-- 目次 -->
<details>
  <summary>目次</summary>
  <ol>
    <li><a href="#概要">概要</a></li>
    <li><a href="#環境構築">環境構築</a></li>
    <li>
      <a href="#実行・操作方法">実行・操作方法</a>
      <ul>
        <li><a href="#configファイル作成">configファイル作成</a></li>
        <li><a href="#起動引数">起動引数</a></li>
        <li><a href="#テレオペノード実行">テレオペノード実行</a></li>
        <li><a href="#アーム追跡バックエンドmeta-quest">アーム追跡バックエンド（Meta Quest）</a></li>
        <li><a href="#新しいロボットへの移植">新しいロボットへの移植</a></li>
        <li><a href="#アームスケールキャリブレーションmeta-quest">アームスケールキャリブレーション（Meta Quest）</a></li>
        <li><a href="#シミュレーションモード">シミュレーションモード</a></li>
      </ul>
    </li>
    <li><a href="#マイルストーン">マイルストーン</a></li>
  </ol>
</details>



<!-- 概要 -->
## 概要

ロボットをジョイスティック（PS4, PS5）、Meta Quest、またはキーボードで遠隔操作するためのパッケージ．\
Meta Questのセットアップについては[こちら](https://github.com/TeamSOBITS/meta_quest_teleoperation)を参照．

本パッケージは**ロボット非依存**です．ロボット固有の設定はすべて1つのconfigディレクトリ
（`config/{robot_name}/`）にまとまっており，起動時に`robot_name:=<名前>`で選択します．
SOBITSロボット（`sobit_home`、`sobit_pro`、`sobit_edu`、`sobit_mini`、`sobit_light`）と
ROBOTIS OpenMANIPULATOR `omx_f`（ロボット記述子を含む[フォーク版](https://github.com/TeamSOBITS/open_manipulator)を使用）用のconfigは同梱済みで，新しいロボットへの移植はこのディレクトリを作成するだけです —
コードやlaunchの変更は不要です（[新しいロボットへの移植](#新しいロボットへの移植)参照）．

対応入力デバイス：`ps4`、`ps5`、`quest`、`keyboard`

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- 環境構築 -->
## 環境構築

ここで，本レポジトリのセットアップ方法について説明します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 環境条件

まず，以下の環境を整えてから，次のインストール段階に進んでください．

| System  | Version |
| --- | --- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS    | Jazzy Jalisco |
| Python | 3.12+ |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### インストール方法

1. ROSの`src`フォルダに移動します．
    ```sh
    cd ~/colcon_ws/src/
    ```

2. 本レポジトリをcloneします．
    ```sh
    git clone -b jazzy-devel https://github.com/TeamSOBITS/sobits_teleop
    ```

3. レポジトリの中へ移動します．
    ```sh
    cd sobits_teleop/
    ```

4. 依存パッケージをインストールします（ROSの依存関係は`package.xml`に宣言されており，`rosdep`でインストールされます）．
    ```sh
    bash install.sh
    ```

5. パッケージをビルドします．
    ```sh
    cd ~/colcon_ws/
    colcon build --symlink-install
    source ~/colcon_ws/install/setup.bash
    ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- 実行・操作方法 -->
## 実行・操作方法

基本的な流れ：

1. ロボットと入力デバイスに対応するconfigファイルを確認・作成する．
2. 入力デバイスをPCに接続する．
3. 適切な引数を指定してテレオペノードを起動する．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### configファイル作成

各ロボットのconfigは`config/{robot_name}/`以下に配置します．
このディレクトリが本パッケージ内で唯一のロボット固有部分です：

| ファイル | 役割 |
|---|---|
| `common.yaml` | トピック名，ループ周期，台車の速度上限 |
| `{device}.yaml` | 使用するデバイスのボタン・軸マッピング（`ps5`と`keyboard`は専用のファイルがなければ`ps4.yaml`を使う） |
| `ps4_servo.yaml`，`keyboard_servo.yaml` | スティックで動かすアーム．`use_moveit:=true use_servo:=true`のとき`{device}.yaml`に重ねて読み込む |
| `arm_backend_plan.yaml` | Plan-and-replaceアーム追跡バックエンドのチューニング（Quest使用時のみ） |
| `arm_backend_servo.yaml` | MoveIt Servoアーム追跡バックエンドのチューニング（Quest / PS4 / キーボード） |
| `arm_scale_calibrator.yaml` | アームリーチキャリブレーションパラメータ（Quest使用時のみ） |

**アームの構成情報**（アームの一覧・planning group・目標/エンドエフェクタのフレーム・
コントローラトピック）は`quest.yaml`（planning group名の`controller_cartesian`グループ）と
`common.yaml`またはロボットディスクリプタ（trajectoryトピックのマップ）に一度だけ定義します．launcherが起動するバックエンドへ
注入するため，2つの`arm_backend_*.yaml`はチューニングのみを持ち，ほぼロボット非依存です．

<details>
<summary>common.yaml（例）</summary>

```yaml
/**:
  ros__parameters:
    robot_topic_name:   # ディスクリプタを持つロボットでは省略
      base_frame: base_footprint
      joint_states_topic: joint_states
      # robot_description_node: /robot_state_publisher   # /<robot_name>の外で動く場合のみ
      joint_trajectory_topic:
        head:      head_position_controller/joint_trajectory
        body:      body_position_controller/joint_trajectory
        arm_left:  arm_left_position_controller/joint_trajectory
        arm_right: arm_right_position_controller/joint_trajectory
      cmd_vel_topic: cmd_vel
      # 任意．<robot_name>名前空間の外でスタックが動くロボット用（例: omx_f）．
      # 既定値: base_footprint / robot_state_publisher / /<robot_name>/move_group
      # base_frame: link0
      # robot_description_node: /robot_state_publisher
      # move_group_node: /move_group

    # 台車の上限 [m/s, rad/s]．controller_velocityのscaleはこれに対する割合．
    base_max_speed:
      linear:  1.0
      angular: 1.0
```

</details>

<details>
<summary>{device}.yaml（例）</summary>

```yaml
/**:
  ros__parameters:

    # ここに列挙したcontrollerだけが読み込まれる．1行コメントアウトで無効化．
    # リスト自体を省略すると，定義されているブロックをすべて有効にする．
    controllers_name:
      - controller_joints
      - controller_poses
      - controller_velocity

    controller_joints:       # 操作するjoint_trajectory_controllerを定義
      groups_name:
        - head
        - arm_left
      head:
        joints_name:
          - head_tilt_joint
          - head_pan_joint
        head_tilt_joint:
          button:      2    # 有効化ボタン
          fast_button: -1   # 任意：押している間、fast_speedで動く．-1で無効
          axis:        1    # ジョイスティック軸
          axis_sign:   1    # 正負を反転する場合は-1
          dominant_over: -1 # この軸より大きい間だけ駆動．-1で無効
          speed:       0.4  # 通常速度 [rad/s]（直動関節は[m/s]）
          fast_speed:  1.5  # 高速モード時の速度（単位は同じ）
          max_lead:    0.15 # 指令値が関節より先行できる距離 [radまたはm]．必須

    controller_poses:        # 定義済みポーズへの移動
      trigger: 8            # 任意の修飾ボタン．不要なら省略
      time_from_start: 3.0  # ポーズ到達までの既定秒数
      poses:                # poses / blends / cycles をブロックに分ける
        poses_name:
        - initial_pose
        - pre_manipulation_pose
        initial_pose:
          button: 2
          # `groups_name`を書くとポーズをこの場で定義し，関節軌道として配信する．
          # 省略した場合はpose_nameをMoveToPoseアクションで解決する．
          groups_name:
            - head
            - arm_left
          head:
            joints_name:    [ head_pan_joint, head_tilt_joint ]
            positions: [ 0.0,            0.0             ]
          arm_left:
            joints_name:    [ arm_left_elbow_joint ]
            positions: [ 2.5 ]
        pre_manipulation_pose:
          button: 3         # `groups_name`なし -> MoveToPoseアクションを使用

    controller_velocity:     # 台車制御
      enable_button: 5      # 有効化．linear/angular 双方を armする
      fast_enable_button: -1 # 任意：押している間fast_scale．enable_axis / fast_enable_axis も使用可
      axis_sign:   1
      linear:
        x_axis:     1
        y_axis:     0
        scale:      0.2      # base_max_speed.linear に対する割合
        fast_scale: 0.6
      angular:
        axis:       3
        scale:      0.2      # base_max_speed.angular に対する割合
        fast_scale: 0.6
```

</details>

ジョグは実測位置ではなく，最後の指令値に毎回の移動量を加えます．重力や摩擦で
指令値より低い位置に止まる関節は，実測位置を基準にすると上に動けないためです．
スティックを離すと何も送らず，コントローラが最後の指令値を保持します．次のジョグは
その指令値から再開しますが，その間に関節が別の要因で動いた場合は実測位置から
再開します．

`max_lead`は指令値を実測位置からこの距離以内に保ちます．動きを妨げられた関節に
指令値がたまり，解放時に飛び出すのを防ぎます．関節が指令値より下がって止まる
距離より大きくしてください．妨げられた関節が押す強さもこの値で決まります．
`max_lead`のない関節はエラーを出して無効になります．

joyメッセージが0.5秒届かない場合（コントローラが抜けたときなど）は，すべて離された
ものとして扱います．台車は停止し，関節は最後の指令値を保持します．

#### ポーズサイクル

`cycles_name`に並べた`controller_poses`のエントリは，ボタンを押すたびに指定した
順序でポーズを1つずつ送り，末尾で先頭に戻ります．

```yaml
controller_poses:
  poses:
    poses_name: [grip_open, grip_two, grip_three]
  cycles:
    cycles_name: [hand_right_grip]
    hand_right_grip:
      button: 6
      exclude_groups: []  # 送らないグループ
      poses: [grip_open, grip_two, grip_three]
```

1回の押下で`exclude_groups`以外のすべてのグループを送ります．ポーズが2つ未満の
場合や，定義されていないポーズを含む場合は起動時に報告され，そのサイクルは
スキップされます．

#### ポーズブレンド

`blends_name`に並べた`controller_poses`のエントリは，1つのグループを2つのポーズ間で
掃引します．入力の符号が行き先のポーズを，大きさが速度を決めるため，離すと
その位置で停止します．グリッパが物体を保持し続けられるのはこのためです．

```yaml
controller_poses:
  poses:
    poses_name: [hand_open, hand_close]
  blends:
    blends_name: [hand_right_grip]
    hand_right_grip:
      exclude_groups: []  # 駆動しないグループ
      from:  hand_open
      to:    hand_close
      enable_axis: 6      # enable_buttonとも-1なら常時有効
      axis: 4             # 符号で行き先，大きさで速度
      axis_sign: -1
      dominant_over: -1   # この軸より大きい間だけ駆動．-1で無効
      to_button: -1       # 軸のないデバイス用のボタン指定
      from_button: -1
      speed: 12.0         # 最大変位時の速度 [rad/s]
```

端点はポーズから取得するため，関節の値の定義は一箇所で済みます．2つのポーズが
共有するグループ（`exclude_groups`を除く）と，その中で共有する関節すべてを駆動
します．定義されていないポーズや，共有する関節がない組み合わせは起動時に報告
され，そのブレンドはスキップされます．

#### ポーズのバックエンド

`controller_poses`の各エントリは，ポーズごとに次の2通りのいずれかで解決されます．

| `groups_name`の記述 | バックエンド | 動作 |
|---|---|---|
| あり | 関節軌道トピック | YAMLに書いた関節と目標値をそのまま各グループのコントローラへ配信する．アクションサーバは不要． |
| なし | `MoveToPose`アクション | `pose_name`のみを送り，ポーズはサーバ側で解決される． |

`groups_name`に並べる名前は`common.yaml`で定義した関節グループである必要があり，
そこから軌道トピックが決まります（グループごとに`joint_trajectory_topic`で
上書き可）．`joints_name`と`positions`は同じ要素数でなければならず，不一致の
グループはロボットを動かす前に起動時エラーとしてスキップされます．記載しない
関節には指令を出さないため，コントローラが最後に保持した値のままになります．
単一グループのポーズなら`groups_name`を省略し，`joints_name`/`positions`をポーズ直下に
書くこともできます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### ロボットディスクリプタ

ロボットが`<robot_name>.robot.yaml`を持つ場合（`sobits_robot_descriptor`参照，現在は`sobit_home`，`sobit_light`，`sobit_pro`，フローティングリグ`en02_op_floating` / `yubi_floating`），
launchがそれを読み込み，次のノードパラメータを上書きします．ロボットの記述パッケージが唯一の情報源になります．

| パラメータ | ディスクリプタの項目 |
|---|---|
| `robot_topic_name.base_frame` | `base_frame` |
| `robot_topic_name.joint_states_topic` | `joint_states_topic` |
| `robot_topic_name.cmd_vel_topic` | `mobile_base.command_topic` |
| `robot_topic_name.joint_trajectory_topic.<group>` | `groups[].command_topic` |

優先順位：ディスクリプタ，`config/{robot_name}/common.yaml`，ノードのデフォルトの順です．
`common.yaml`にディスクリプタと同じキーが残っている場合はディスクリプタが優先され，
launchがそのキー名を警告します．Questのアームバックエンドも`joint_trajectory_topic`と
`base_frame`を同様に取得します．

起動時に，`controller_joints`・`controller_poses`・`controller_tracking`のグループと関節は
すべてディスクリプタに存在する必要があります（`uncommanded_joints`も含む）．存在しない場合は
既知の名前を表示して起動を中止します．デバイスYAMLの関節リストは関節ごとの割り当てを持つため残します．
`quest.yaml`の`controller_cartesian.<arm>`の`end_effector_frame_name`/`target_frame_name`は，
`control.group`がそのアームである`ee`エントリと一致する必要があります．
`controller_cartesian`のグループ名はMoveItのプランニンググループ（SRDF）でもあります．ディスクリプタのグループと
異なる場合は`common.yaml`にその`joint_trajectory_topic`を残します：SOBIT LIGHTはジョグが`manipulator` /
`end_effector`（ディスクリプタ），追跡が`arm`（SRDF）です．

ディスクリプタは任意です．持たないロボット（`sobit_mini`，`sobit_edu`など）では
infoログを1行出して従来どおり`common.yaml`を使うため，それらの`common.yaml`には
`robot_topic_name`ブロックが必要です．

### 起動引数

すべての設定はCLI引数で指定します．launchファイルを直接編集する必要はありません．

| 引数 | デフォルト | 説明 |
|---|---|---|
| `robot_name` | `sobit_home` | ロボット名（configディレクトリの選択に使用） |
| `device` | `ps4` | 入力デバイス：`ps4`、`ps5`、`quest`、`keyboard`（`ps5` = DualSense．`ps5`と`keyboard`は`config/{robot_name}/{device}.yaml`があればそれを，なければ`ps4.yaml`を読む．[PS4 / PS5](#ps4--ps5)参照） |
| `joystick_device` | `/dev/input/js0` | ジョイスティックデバイスパス（PS4/PS5のみ） |
| `ros_ip` | `127.0.0.1` | QuestのTCPエンドポイント（`ros_tcp_endpoint`）の`ROS_IP`．既定値はUSB接続用（launchが`adb reverse tcp:10000 tcp:10000`を実行），Wi-Fi接続ではPCのIPを指定 |
| `use_ds4drv` | `false` | `ds4drv`を同時起動する（PS4のみ．ds4drvはDualSense非対応のため`ps5`では無視） |
| `keyboard_config` | `config/keyboard_joy.yaml` | キーボードのキー配置．記録用のキーを加えた[sobits_vla_tools](https://github.com/TeamSOBITS/sobits_vla_tools)の配置などを指定できる |
| `use_moveit` | `false` | アーム追跡バックエンドを起動する（plan: Questのみ，Servo: Quest / PS4 / PS5 / キーボード） |
| `use_servo` | `false` | Plan-and-replaceの代わりにMoveIt Servoバックエンドを使用する（`use_moveit:=true`が必要） |
| `use_wbc` | `false` | 代わりに全身制御器（`sobits_wbc`）で追従する．`move_group`は不要（Quest / PS4 / PS5 / キーボード） |
| `wbc_mode` | `arm_only` | `arm_only`は昇降軸を固定，`arm_lift`は昇降軸も使う |
| `use_sim_time` | `false` | シミュレーション時刻を使用する（シミュレータ共通） |
| `hand_left_type` / `hand_right_type` | `en02_op` | 各アームのエンドエフェクタ（`en02_op`，`yubi`，`none`）．ロボットのlaunchと同じ値．ディスクリプタでこれらを宣言するロボット（SOBIT HOME）では，コントローラのプリセットを`config/hands/<hand>.yaml`（`poses`）から取得し，ハンドにない関節のジョグ割り当てを削除し，`none`ではその側のハンド割り当てをすべて削除する |
| `yubi_model` | `lab` | `yubi`ハンドのYUBIビルド（`lab`，`official`）（`config/hands/yubi.yaml`の`variants`） |
| `hand_retarget` | `none` | Questのハンドトラッキングで動かすハンド：`none`，`left`，`right`，`both`（`hand_retarget.py`） |
| `hand_retarget_backend` | `rules` | リターゲティング方式：`rules`（角度・ピンチのマップ）または`dex`（dex-retargetingのDexPilot，EN02-OPのみ） |
| `hand_retarget_mode` | （空） | EN02-OPの開始モード：`3finger` / `2finger`（空ならconfigの既定値） |
| `arm_from_hand` | `false` | `hand_retarget`の側のアームが，コントローラの代わりにトラッキングした手首（`<side>_hand_odom`）に追従する |

フローティングリグでは`floating_input`，`hand_roll`，`record`，`record_directory`，`task`が加わります
（[シミュレーションのフローティングエンドエフェクタ](#シミュレーションのフローティングエンドエフェクタen02_op_floatingyubi_floating)参照）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### テレオペノード実行

#### PS4 / PS5 / キーボードの共通配置

SOBITSの全ロボットで同じ配置を使う．各ロボットは`config/{robot_name}/`に専用の`ps4.yaml`と`keyboard.yaml`を持ち，
`test/test_shared_layout.py`が一致を確認する．変更するときは両方のファイルと全ロボットを同時に変更すること．ボタンを押しながら
スティックを動かし，離すと止まる．該当する部位のないロボットではボタンは無視される．

| 操作 | PS4 / PS5 | キー |
| --- | --- | --- |
| 頭部 | △ + 左スティック | q |
| 肩 | ○ + 左スティック | w |
| 肘 | × + 左スティック（`sobit_pro`の下側の肘は右スティック） | e |
| 手首 | □ + 左スティック | r |
| 胴体（`sobit_home`の昇降，`sobit_mini`の回転） | R2 + 左スティック | a |
| 台車 | R1 + 左スティックで移動，右スティックで旋回 | f |
| ハンドの直線移動（Servo） | L2 + 左スティック，右スティックで上下 | d |
| ハンドの回転（Servo．`sobit_home`，`sobit_light`） | L2 + R2 + 左スティックで傾き・ロール，右スティックで旋回 | d + a |
| グリッパの微調整 | L1 + スティック上（開く）/ 下（閉じる） | s |
| グリッパの開閉 | L3．右グリッパはR3 | c，v |
| 登録ポーズ | SHARE + △ 初期，○ 検出，□ 運搬，× ロボット固有 | z + q，w，r，e |
| アームの切替（Servo，`sobit_home`） | OPTIONS | x |

- 双腕のロボットでは，左スティックが左のアームとグリッパ，右スティックが右のアームとグリッパを動かす．
- 肩，肘，手首のいずれも，スティック上でハンドが上がり，下で下がる．スティック左で左に動く，または左にロールする．
- キーボードでは左手で部位のキーを押し，右手で方向を入力する．i / k / j / lが左スティックの上 / 下 / 左 / 右，
  p / ; / u / oが右スティックになる（矢印キーも同じ）．`config/keyboard_joy.yaml`がキーにPS4のボタン番号を
  割り当てるため，`keyboard.yaml`の値は`ps4.yaml`と同じになる．
- L2でハンドを動かしている間，関節，グリッパの微調整，台車は止まる．L2を離したときに押したままのボタンは，押し直すと再び有効になる．

#### PS4 / PS5

1. コントローラをBluetoothでPCとペアリングする．
2. `jstest-gtk`コマンドで接続を確認する．
3. 起動する：
    ```sh
    ros2 launch sobits_teleop sobits_teleop.launch.py \
      robot_name:=sobit_home \
      device:=ps4
    ```
   DualSense（PS5）は`device:=ps5`．Linux 5.12以降のカーネルドライバ（`hid-playstation`）はDualShock 4（`hid-sony`）と
   同じjoyのボタン・軸配置になるため，`ps5.yaml`のないロボットでは`ps4.yaml`を読む（launchがその旨を1行表示する）．

> [!Note]
> `ps4.yaml`のマッピングはカーネルの配置に従う（ボタン0–3 = ×，○，△，□，軸0/1 左スティック，3/4 右スティック，2/5 L2/R2）．
> `ds4drv`の仮想ジョイスティックはボタン・軸の順序が異なる（□ = 0，× = 1，右スティックは軸2/5）ため，
> `use_ds4drv:=true`では`joystick_device`をカーネルのデバイスに向け，`jstest-gtk`で確認すること．
> Dockerコンテナ内で`ds4drv`を使用する場合は、`/dev/input/`と`/run/udev`をマウントすること．

#### Meta Quest

1. QuestをUSBで接続する（launchが`adb reverse tcp:10000 tcp:10000`を実行する．`ros_ip`は既定値のまま，
   アプリのROS IPは`127.0.0.1`にする）．またはQuestとPCを同一Wi-Fiネットワークに接続し，PCのIPアドレスを確認する：
    ```sh
    hostname -I
    ```
2. テレオペノードを起動する（Wi-FiではPCのIPを指定）：
    ```sh
    ros2 launch sobits_teleop sobits_teleop.launch.py \
      robot_name:=sobit_home \
      device:=quest \
      ros_ip:=<PC_IPアドレス>
    ```
3. Questでアプリを起動し，**Edit**ボタン（ロボット選択画面またはHUDバー）で同じROS IPを設定してロボットを選ぶ．

Meta Questのセットアップは[meta_quest_teleoperation](https://github.com/TeamSOBITS/meta_quest_teleoperation)を参照．

#### キーボード

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=sobit_home \
  device:=keyboard
```

先に「KeyboardJoy Control Window」をクリックすること．キー入力はこのウィンドウが選択されている間だけ有効で，選択が外れると
ロボットは止まる．

#### シミュレーションのフローティングエンドエフェクタ（`en02_op_floating`，`yubi_floating`）

ロボットなしのデータ収集：EN02-OPまたはYUBIのハンドと頭部カメラがQuestに追従します．各ハンドパッケージが
リグ（`<hand>_floating`．名前空間であり，Questアプリのハンドのみのプロファイル「<HAND>」でもある）を持ち，
他のロボットと同様にそれぞれの`sim_minimal.launch.py`で起動します（ワールドとリグを一緒に，どのシミュレータでも）．
テレオペがそれを動かします．

```sh
# 1. ワールドとリグ（gz | mujoco | isaac．isaacは先にホストでurdf2usd_ros/scripts/isaac_sim.shを起動）
ros2 launch en02_op_description sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena \
  robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854
# 2. Questのエンドポイント，リターゲティング，頭部追従，レコーダ
ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=en02_op_floating use_sim_time:=true \
  hand_left_type:=en02_op hand_right_type:=en02_op hand_retarget:=both floating_input:=hand record:=true
```

YUBIの場合：`yubi_description`と`robot_name:=yubi_floating`，`hand_*_type:=yubi`（と`yubi_model`）．`robot_name:=<hand>_floating`
は`device:=quest`を設定します．ハンドは`hand_retarget`を通じてコントローラまたはトラッキングした手に追従し，頭部カメラは
ヘッドセットに追従します．コントローラ入力では指はSOBIT HOMEのボタンで動きます（`config/floating/quest.yaml`を読む
`sobits_teleop`ノード．`config/sobit_home/quest.yaml`のハンド部分）．トラッキングした手はリターゲティングされます．
リグとテレオペには同じハンドを指定してください（`hand_left_type` / `hand_right_type`．片側は`none`でも可）．
リグの引数は`--show-args`で，テレオペの引数（`floating_input`，`hand_roll`，`record`，`task`）は
`launch/include/floating_teleop.launch.py`で確認できます．シミュレータなし：ハンドパッケージの
`robot.launch.py simulator:=mock`（モックハードウェア，ハンドはワールドに固定，頭部カメラなし）．

`device:=quest`のロボットには（フローティングリグに限らず）次も起動します：
- `quest_record_bridge`：アプリのRecord / Save / Discard（レコーダ動作中に表示）が
  `/<robot_name>/vla_rosbag_collection`（ゲームパッドのボタンと同じレコーダ）に届きます．
- アプリのInput切り替え（`hand_retarget`動作中に表示）：`controller`では指をJoyのボタンに任せ，
  `hand`ではトラッキングした手をリターゲティングします．このため，リターゲティングする側もJoyのハンド割り当てを残します．

#### ロボットなしの単体ハンド（`hand_standalone.launch.py`）

EN02-OPまたはYUBIのハンド1つを，固定またはフローティングで，モックハードウェア・Gazebo・実サーボ上で起動します．
リターゲティングの確認用です（`retarget:=true`．`fake_hand:=true`でQuestの代わりに`fake_quest_hand.py`を使用）：

```sh
ros2 launch sobits_teleop hand_standalone.launch.py hand:=en02_op side:=right mount:=floating hardware:=mock
```

引数：`hand`（`en02_op` | `yubi`），`side`，`mount`（`fixed` | `floating`），`hardware`（`mock` | `gz` | `dynamixel`），
`variant`（YUBIのビルド），`port`，`rviz`，`gz_gui`，`world`，`retarget`，`backend`（`rules` | `dex`），`fake_hand`，
`fake_palm`，`hand_roll`．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### アーム追跡バックエンド（Meta Quest）

ハンドコントローラのTFポーズをリアルタイムで追従するバックエンドが3種類あります．
いずれも同じインタフェース — `{side}_target_link` TFと
`/{robot_name}/{arm_name}/moveit_track_enabled`（`std_msgs/Bool`，グリップボタンが
自動でパブリッシュ）— を使うため，launch引数1つで切り替えられます．

| バックエンド | 選択方法 | 追従方式 |
|---|---|---|
| Plan-and-replace（`moveit_arm_controller`） | `use_moveit:=true` | MoveIt2で短いCartesian計画をストリーミング；特異点付近はOMPLへフォールバック |
| MoveIt Servo（`servo_node` + `servo_target_bridge`） | `use_moveit:=true use_servo:=true` | アームごとの`moveit_servo`インスタンスが50Hzで微分IK |
| 全身制御器（`sobits_wbc`） | `use_wbc:=true` | 両腕と（`wbc_mode:=arm_lift`では）昇降軸を1つのソルバで100Hz制御し，体や腕同士の衝突を避ける（`sobits_wbc/config/<robot>.yaml`があるロボット） |

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=<robot_name> \
  device:=quest \
  ros_ip:=<PC_IPアドレス> \
  use_moveit:=true \
  use_servo:=true        # 省略するとPlan-and-replaceバックエンド
```

MoveItの2つのlauncherは`launch/include/`にあり，アーム構成をデバイスyaml（`quest.yaml`または`{device}_servo.yaml`）/`common.yaml`から
注入するため，バックエンドのconfigはチューニングのみです．

#### Plan-and-replaceのチューニング — `config/{robot_name}/arm_backend_plan.yaml`

```yaml
arm_teleop:
  update_rate_hz:          50.0   # 追従ループ周波数
  max_cartesian_step_m:    0.10   # 1サイクルの最大ステップ
  eef_step_m:              0.02   # Cartesian補間解像度
  min_cartesian_fraction:   0.2   # この値を下回るとOMPLにフォールバック
  replan_threshold_m:      0.03   # 目標がこの距離動いたら再計画
  preempt_threshold_m:     0.30   # 実行中の軌道をキャンセルする距離
  arrival_threshold_m:     0.03   # EEがこの距離以内なら計画をスキップ
  velocity_scaling:        0.90
  acceleration_scaling:    0.80
  publish_mode: topic             # 軌道ストリーミング（テレオペに最適）
```

#### Servoのチューニング — `config/{robot_name}/arm_backend_servo.yaml`

Servoスタック全ノードで1ファイル；共有の`/**:`セクションがチューニングを持ちます．
移植時に確認すべきロボット依存の項目：

```yaml
moveit_servo:
  scale: {linear: 1.5, rotational: 3.0}  # EE速度上限 [m/s, rad/s]
  publish_joint_velocities: false  # アームのJTCが終端速度非ゼロの軌道を
                                   # 拒否する場合はfalseのまま
  lower_singularity_threshold: 50.0       # KDLではハードストップ必須（関節
  hard_stop_singularity_threshold: 200.0  # ワインドアップ）；下記DLSソルバ使用時は
  joint_limit_margins: [0.02]             # 両方を〜1e17に（ゲート無効）

servo_bridge:
  pose_rate_hz: 100.0
  max_reach: 1.10   # 各アームの肩を中心としたリーチクランプ球の半径 [m]
                    # — 対象ロボットの肩→EEチェーン長の約90〜95%に設定
```

bridgeは目標を`max_reach`球にクランプするため，届かない位置の手をアームが追いかけて
完全伸展の特異点に陥ることを防ぎます．

`launch/include/arm_backend_servo.launch.py`を直接includeするlaunch（例：`sobits_vla_deploy`）は
`servo_params_file:=<yaml>`を渡せます：servoノード用に`arm_backend_servo.yaml`の後に読み込む追加の
パラメータファイルです（呼び出し側ごとのチューニング．空なら無し）．

##### IKソルバ（DLS）

Servoはポーズ指令に対して自前のヤコビアン計算を行わず，20 msごとに計画グループの
MoveIt IKプラグインへ「現在姿勢＋1ステップ」を`return_approximate_solution`付きで
解かせます．特異面や関節限界が作業空間を横切る所では，KDLのNewton-Raphsonは停止する，
IK枝を飛び移る（約2 radのロール反転→関節ワインドアップ），あるいは「wiggle」の
ランダムステップを返します：sobit_light（手首ピッチ0，肘の最大リーチ，手首中心が
肩ロール軸上）でも，sobit_home（テーブル高さのリーチが0.56 mで凍結，大きな手の動きの
大半で関節限界ストール，片腕だけハルト）でも同様です．本パッケージは両者向けに
減衰最小二乗（DLS）プラグイン`sobits_teleop/DLSKinematicsPlugin`を同梱します：
決定的・局所的で，関節ステップが有界，最小特異値が小さくなるほど減衰が増し，
関節クランプ（限界に達した関節はそこに固定し，残りの関節で残差を解き直す）と，
冗長アーム向けの零空間姿勢バイアスを備えます．

Servo専用に選択するにはservo用yamlに次を書きます — `move_group`，planバックエンド，
RVizは`kinematics.yaml`のソルバのままです（ランチャがパラメータ順を調整し，この
ブロックが優先されます）：

```yaml
robot_description_kinematics:
  <arm_group>:
    kinematics_solver: sobits_teleop/DLSKinematicsPlugin
    kinematics_solver_timeout: 0.005
    length_scale: 0.3            # m；リーチの約0.7倍；ヤコビアンの行を無次元化
    orientation_weight: 0.3      # 遠隔操作：手の位置を守り，姿勢から先に譲る
    damping_min: 0.01            # 常時の減衰
    damping_max: 0.1             # sigma_min -> 0 で追加される減衰
    singular_value_threshold: 0.05
    max_step: 0.2                # 反復あたりの rad
    joint_limit_margin: 0.03     # servoのjoint_limit_marginsより大きく
    min_singular_value: 0.005    # 返す状態を特異面より深くしない
    joint_clamping: true         # 限界に達した関節をそこに固定し，残りで解き直す
    # 7自由度アームのみ：零空間で関節ベクトルへ寄せる（既定：可動域中央）
    posture_gain: 0.5
    posture_step: 0.005          # 1回の求解あたりの rad
    posture_target: [-0.75, -1.22, -0.2, 2.5, 0.0, 0.0, 0.0]
    # position_priority（false）：タスク優先モード，sobit_homeでは不安定なので使わない
```

Servo自身の条件数ゲートは生のヤコビアン（mとrad混在）を使うため，0.4 mのアームでは
1 mのアームより5〜10倍悪い値になります．このソルバと組み合わせる場合は
`*_singularity_threshold`を非常に大きく（両ロボットとも1e17/1e18）してください；
ステップの有界性はDLSの減衰が保証します．sobit_lightのGazebo検証（3つの特異面を
横切る経路）では，KDL 250/900で経路あたり2〜11回のハルト，1ティックで0.5〜0.8 rad
の跳び，radial押し込みで中央値9 cmの誤差だったものが，DLS＋ゲート無効では
ハルト0，ティックあたりのステップは関節速度制限以下，軸横切りと床への降下で
p95誤差1 cm未満になりました．sobit_home（テーブル高さの両腕6段階折り畳みを含む
13経路）ではハルト0，反転0，関節限界ティック0；15 cm／30 degのリサージュは
p95誤差32 cm・56 deg（KDL）から15 cm・15 degに，60 degのヨー掃引は0.9 radの反転・
90 degから1.3 cm・29 degになりました．最大リーチは変わらず（物理限界），要求姿勢では
届かない目標はストールの代わりに位置数cm＋約12 degの傾きで済みます
（`ros2 run sobits_wbc tracking_test.py --robot <robot> --path <p>`；7自由度アームでは絶対経路に
`--reference-frame`が必要）．手首特異点付近では手のヨーが遅れますが，これは設計上の
ものです — 6自由度アームは前腕をロールし直さずに水平な手をヨーさせることができません．

##### 特異点ハルトからの復帰

`hard_stop_singularity_threshold`を超えるとServoは非常停止をラッチし
（`HALT_FOR_SINGULARITY`），以降はポーズ指令を無視します．そのため目標を
与え直すだけでは復帰できず，本来はグリップを離して特異点から離れた位置で
握り直す必要があります．bridgeは各Servoの`~/status`を監視し，自動で復帰します．

```yaml
servo_bridge:
  reset_on_halt: true           # ラッチされたハルトで下記の復帰処理を実行
  reset_cooldown_s: 2.0         # 復帰試行の最小間隔
  halt_debounce_s: 0.0          # これより短いハルトは無視（DLS使用時は0.1）
  joint_escape_time_s: 1.0      # 脱出軌道の所要時間．0で無効
  joint_escape_lookback_s: 1.0  # この秒数だけ遡った姿勢へ脱出する
  escape_step: 0.005            # 1周期あたりのデカルト移動量 [m]．0で無効
  escape_timeout_s: 2.0         # これを超えたら諦めて握り直しを促す
```

復帰処理はServoを一時停止し，**関節空間で**アームを脱出させてから，脱出軌道が
実行される時間を待ってServoを再開します．関節空間の指令はヤコビアンを使わない
ため，特異点に阻まれません．脱出先は最新の姿勢ではなく`joint_escape_lookback_s`
だけ遡った関節配置です — ハルト直前の指令は特異点のすぐ隣にあり，そこへ戻ると
再びハルトするためです．`escape_step`はデカルト指令を最後に正常だったEE姿勢へ
向けて戻しますが，これはアームが特異点上に停止する前にしか効果がありません．
ハルトが`escape_timeout_s`を超えて続く場合は上書きを解除して握り直しを促すため，
復帰不能なハルトがアームを永久に拘束することはありません．

##### アームごとの命名

アームごとのフレームやトピックはテンプレートからアーム名を使って導出されるため，
規約に従うアームは個別の設定を一切必要としません．`{arm}`はアーム名そのもの
（`arm_right`），`{side}`は`arm_`接頭辞を除いた名前（`right`）に展開されます．

```yaml
servo_bridge:
  naming:
    reach_origin_frame:      "{arm}_shoulder_tilt_link"
    servo_node:              "servo_{arm}"
    enable_topic:            "{arm}/moveit_track_enabled"
    joint_traj_topic:        "{arm}_position_controller/joint_trajectory"
    status_topic:            "{servo_node}/status"
```

ロボットのリンク名が異なる場合はテンプレートを書き換えてください．再ビルドは
不要です．`status_topic`は解決後のノード名から`{servo_node}`を展開するため，
`servo_node`を上書きすればそれに追従します．特定のアームだけ変えたい場合は
`servo_bridge.{arm_name}.*`に直接キーを書けば，テンプレートより優先されます．

ターゲットフレームとエンドエフェクタフレームはここに含めません．デバイスyamlが
それらの定義元であり，servoのlauncherがbridgeへ転送するため，定義は一箇所です．
bridgeを単体起動した場合はC++側の既定値が使われます．

Servoバックエンドには`moveit_servo`（`package.xml`に宣言され，`install.sh`の`rosdep`でインストール）と，
`/{robot_name}`名前空間で動作中の`move_group`が必要です — launcherが起動時に
ロボットモデルをそこから取得します．

#### グリッパ操作（Quest，両バックエンド共通）

| 入力 | 動作 |
|---|---|
| グリップボタン（`enable_axis`） | 押している間アームを追従（`controller_cartesian`） |
| ポーズボタン | 把持ポーズを順に送る（`controller_poses`のcycle） |
| トリガ + スティック左右 | 把持ポーズ間を掃引（`controller_poses`のblend） |
| トリガ + スティック上下 | 把持タイプ関節を回転（`controller_joints`のエントリ） |

#### 追従関節グループ（Quest）

`controller_tracking`グループはTFフレームに追従します．各関節は
ラッチ以降のフレーム移動量のうち1成分を受け取ります．グループ名は自由で
（`head`、`neck`、`torso`など），それぞれ独立したラッチを持ち，いくつでも
定義できます．

```yaml
controller_tracking:
  groups_name: [head, body]
  head:
    enable_axis: 2                  # 押している間ラッチ
    target_frame_name: "hmd_odom"   # 追従するフレーム
    motion_scale: 1.0
    joints_name: [head_pan_joint, head_tilt_joint]
    head_pan_joint:  { type: rotation, axis: yaw,   sign:  1 }
    head_tilt_joint: { type: rotation, axis: pitch, sign: -1 }
  body:
    enable_axis: 2                  # headと同じトリガ．ラッチは別
    target_frame_name: "hmd_odom"
    motion_scale: 1.0
    pivot_offset: [-0.10, 0.0, -0.08] # HMD原点 -> 首の回転中心，HMDの軸（m）
    joints_name: [body_lift_joint]
    body_lift_joint: { type: prismatic, axis: z, sign: 1 }
```

| キー | 意味 |
|---|---|
| `type` | `rotation`（roll/pitch/yaw）または`prismatic`（x/y/z） |
| `axis` | フレーム差分のどの成分で関節を駆動するか |
| `sign` | 反転する場合は`-1`．既定は`1` |
| `pivot_offset` | グループ単位．並進はフレームのこの点で`base_frame`の軸で測る．首を中心にうなずくとヘッドセットは動くが回転中心は動かないため，prismatic関節を駆動しなくなる．既定`[0, 0, 0]`＝フレーム原点 |

rotation関節はラッチ以降のフレームの回転をラッチ時のフレームで受け取り，
prismatic関節は回転中心の点の`base_frame`での並進を受け取ります．
1つのグループ内でrotationとprismaticを混在させられます．グループの関節は
すべて`robot_topic_name.joint_trajectory_topic.<group>`にまとめて配信されます．

ラッチはTFではなく`/joy`のトリガ状態で駆動されるため，QuestのTFが途切れている
間でも離せば必ず追従が停止します．TFが復帰した際は現在の姿勢で再アンカーする
ため，途切れていた分の差分が一度にジャンプとして現れることはありません．
不正な`type`，その`type`に存在しない`axis`，使用可能な関節が1つも残らない
グループは，起動時に報告してスキップします．

#### Cartesianグループ（Quest）

`controller_cartesian`グループはコントローラの姿勢からエンドエフェクタを駆動します．
関節位置として配信するのではなく，アーム追従バックエンドに渡されます．

```yaml
controller_cartesian:
  groups_name: [arm_right, arm_left]
  arm_right:
    enable_axis: 7                  # グリップ．押している間追従
    controller_frame_name: "right_controller_odom"
    controller_echo_frame_name: "right_controller_link"
    end_effector_frame_name: "hand_right_end_effector_link"
    target_frame_name: "right_target_link"
    motion_scale: 2.0
    proximity_threshold: 0.0        # m．0で即ラッチ
    proximity_angle_threshold: 0.0  # rad
```

2つのブロックは独立しています．`controller_tracking`はフレームの移動量を指定した
関節に割り当て，`controller_cartesian`はアームに解くべき姿勢を与えます．どちらの
アームバックエンドのlauncherも`controller_cartesian.groups_name`から対象アームを
決定します．

#### Cartesianグループ（PS4 / キーボード + Servo）

`use_moveit:=true use_servo:=true device:=ps4|ps5|keyboard`では`{device}.yaml`に重ねて
`{device}_servo.yaml`を読み込みます．`axes`を持ち`controller_frame_name`を持たない
グループは，同じtarget TFをスティックで動かします．enableを押すとtargetが
エンドエフェクタに合わせられ，スティックで`robot_topic_name.base_frame`（既定`base_footprint`）上の速度として移動します．
あとはQuestと同じく`servo_target_bridge`がposeとしてServoへ送ります．
他の操作はそのまま使えますが，enableを押している間，関節と台車は止まります．

```yaml
controller_cartesian:
  select_button: 9                # 任意: アーム切替（enable離し時）
  groups_name: [arm_right, arm_left]
  arm_right:
    end_effector_frame_name: hand_right_end_effector_link
    target_frame_name: right_target_link
    enable_button: 6              # 押している間動く
    rotate_button: 7              # 任意: 同時に押している間はハンドを回転
    axes: [1, 0, 4]               # base座標のx, y, z
    rotate_axes: [0, 1, 3]        # ロール，ピッチ，ヨー: 左で左ロール，上で上向き，左で左旋回
    linear_speed: 0.06            # 最大倒し時 m/s
    angular_speed: 0.25           # 最大倒し時 rad/s
```

targetは実際のエンドエフェクタから5 cm / 0.3 rad以上先行しないため，
リミットで止まったアームがenableを離した瞬間に跳ねることはありません．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### 新しいロボットへの移植

1. `config/{robot_name}/`を作成し，`common.yaml`（コントローラトピック）と使用する
   デバイスごとの`{device}.yaml`を用意する．
2. Questでアームテレオペを行う場合，`quest.yaml`の`controller_cartesian`に`arm_<side>`
   グループ（`target_frame_name:`、`end_effector_frame_name:`、グリッパのマッピング）を
   追加する — これが両バックエンド共通のアーム構成の単一定義源になります．
3. 既存ロボットの`arm_backend_plan.yaml`/`arm_backend_servo.yaml`をコピーし，
   チューニングを調整する（`max_reach`をアーム長に合わせる；速度上限；しきい値）．
4. `robot_name:={robot_name}`で起動する — それ以外の変更は不要です．

前提条件：アームが`joint_trajectory_controller`のトピックインタフェースで駆動される
こと（`common.yaml`参照），アームごとに1つのplanning groupを持ち，SRDFの最後のリンクが
エンドエフェクタであるMoveIt configがあること，`/{robot_name}`名前空間で`move_group`
が動作していること．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### アームスケールキャリブレーション（Meta Quest）

`quest.yaml`の`motion_scale`パラメータは人間のアームリーチとロボットのアームリーチを対応付けます．servo自身のEE速度上限である`moveit_servo.scale`とは別物のため，名前を分けています．`arm_scale_calibrator`ツールを使うと，適切な`motion_scale`値を自動的に計算できます．

#### 実行タイミング

オペレータごとに一度実行する（ロボットURDFのアームリーチが変わった場合も再実行）．結果を`config/{robot_name}/quest.yaml`の`controller_cartesian.arm_right.motion_scale`と`controller_cartesian.arm_left.motion_scale`に設定する．

#### 設定ファイル

`config/{robot_name}/arm_scale_calibrator.yaml`：

```yaml
robot_arm_reach_m: 1.2926      # 肩からEEまでのフルキネマティックチェーン（URDFより）

right_frame:  "right_controller_odom"
left_frame:   "left_controller_odom"
parent_frame: "base_footprint"

grip_axis: 7                   # Joyメッセージにおける右グリップの軸インデックス
```

**片腕ロボット**の場合、使用しない側のフレームを`""`に設定する：

```yaml
right_frame: "right_controller_odom"
left_frame:  ""   # 無効化 — 右アームのみ計測
```

#### 起動方法

```sh
ros2 run sobits_teleop arm_scale_calibrator --ros-args \
  --params-file install/sobits_teleop/share/sobits_teleop/config/{robot_name}/arm_scale_calibrator.yaml \
  -p joy_topic:=/{robot_name}/joy
```

> [!Note]
> `{robot_name}`は使用するロボット名に置き換える（例：`sobit_home`）．

#### 手順

**ステップ1 — 開始位置の設定**
1. 両コントローラーを持ち、自然な立ち姿勢をとる．
2. **両腕をまっすぐ前方に伸ばす**（ロボットの方向を向くように）．
3. **右グリップボタン**を押して離し、開始位置を記録する．

**ステップ2 — T字ポーズへのスウィープ**
1. 両腕をゆっくりと**左右真横に開いていく**（肘を伸ばしたまま）．
2. T字ポーズで完全に腕が伸びたら、**右グリップボタン**を押して離す．

> [!Note]
> スウィープは2秒以上かける必要がある．短すぎる場合は警告が表示され、再度試みることができる．

#### 結果の確認

```
=== RESULTS ===
  Human arm reach used   : 0.9150 m
  Robot arm reach        : 1.2926 m

  Recommended motion_scale = 1.2926 / 0.9150 = 1.4126

Update config/sobit_home/quest.yaml:
    motion_scale: 1.4126   # (both right and left)
```

表示された`motion_scale`値を`quest.yaml`に設定する：

```yaml
controller_cartesian:
  arm_right:
    motion_scale: 1.4126
  arm_left:
    motion_scale: 1.4126
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

---

### シミュレーションモード

シミュレーション（Gazebo，MuJoCo，Isaac Sim）と組み合わせて使用する場合は`use_sim_time:=true`を指定する：

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=sobit_home \
  device:=keyboard \
  use_sim_time:=true
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- マイルストーン -->
## マイルストーン

- [ ] 疑似逆運動学の追加
- [ ] パラメータ読み込みを `generate_parameter_library` に移行（設定ミスを起動時エラーに）
- [ ] 左腕ハード復帰後に `check_collisions: true` へ戻す（必要なら ACM でペア除外）

現時点のバグや新規機能の依頼は[Issueページ][issues-url]をご覧ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

<!-- MARKDOWN LINKS & IMAGES -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobits_teleop/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobits_teleop/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobits_teleop/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobits_teleop/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[license-url]: LICENSE
