# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for N-Way Blender & WeightController (Maya 2014 - 2027).

Supports both identical-topology meshes and arbitrary meshes with different vertex counts,
topologies, scales, and orientations via full-auto (Non-Rigid ARAP ICP, UV-space, Closest-Point)
and semi-auto (vertex-pair landmarks, surface-constrained landmark locators, baked registered meshes).

Legacy usage:
    import ui_nwayBlender as ui
    ui.UI_NwayBlender()
"""

import math
import os
import maya.cmds as cmds
import maya.mel as mel
import maya.OpenMaya as OpenMaya

DEFORMER_TYPES = ["nwayBlender"]
OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "N-Way Blender",
        "how_title": "How to Use",
        "how_body": (
            "1. Select source blend meshes (same OR different topology).\n"
            "2. Shift-select the target (base) mesh last, then click 'Create nwayBlender'.\n"
            "3. Adjust Blend Weights sliders, or drag a WeightController ('Move Handle').\n"
            "4. For cross-topology meshes, auto-correspondence runs automatically.\n"
            "   Use 'Suggest LM' -> move red target locators -> 'Apply LM' to guide it."
        ),
        "create_nway": "Create nwayBlender",
        "create_wc": "Create WeightController",
        "paint": "Paint Weights",
        "vcol": "Toggle Vertex Color",
        "open_sample_btn": "Open Sample Scene",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "sel_target": "Target",
        "select": "Select",
        "add_mesh": "Add Meshes",
        "build_pad": "Build 2D Controller Pad",
        "zero_weights": "Zero All Weights",
        "center_pad": "Center Pad",
        "paint_card": "Paint Weights",
        "solo": "Solo",
        "sel_one": "Sel",
        "delete": "Delete",
        "remove": "Remove",
        "connect_nway": "Connect to N-Way:",
        "connect_btn": "Connect",
        "disconnect_btn": "Unlink",
        "move_handle": "Move Handle",
        "sec_basic": "Blending Settings",
        "sec_corr": "Mesh Correspondence (Auto / Semi-Auto)",
        "sec_weights": "Blend Weights",
        "sec_vis": "Energy Visualisation",
        "sec_wc": "Weight Controllers",
        "rebind": "Recompute Correspondence",
        "add_lm": "+LM (Sel)",
        "suggest_lm": "Suggest LM",
        "apply_lm": "Apply LM",
        "clear_lm": "Clear LM",
        "bake_reg": "Bake Reg",
        "badge_same": "Same: {0}v",
        "badge_mapped": "Auto-Mapped: {0}v -> {1}v",
        "badge_lm": "LM: {0}",
        "presets": "Presets:",
        "p_lie": "Lie (SRL)",
        "p_quat": "Quat+Lin",
        "p_log3": "Log GL(3)",
        "p_linear": "Linear",
        "empty": "No nwayBlender or weightController nodes in the current scene.",
        "sel_none": "Selection: none (select source mesh(es) -> Shift-select base target mesh last)",
        "sel_one_msg": "Selection: {0} (Shift-select base target mesh last)",
        "sel_ready": "Ready: Sources ({0})  ->  Base Target = {1}",
        "card_conn": "Sources: {0}  ->  Target: {1}",
        "warn_sel_nway": "Select blend source mesh(es) first, then Shift-select the target mesh last.",
        "warn_sel_wc": "Select vertex handle transforms first, then Shift-select the controller transform last.",
        "warn_sel_lm": "Select matching vertices on both the base mesh and blend source mesh.",
        "warn_no_target": "No target mesh is connected to {0}.",
        "warn_pad_min": "{0} needs at least 2 connected blend meshes to build a 2D controller pad.",
        "warn_no_lm_grp": "No landmark locator group found for index {0}. Click 'Suggest LM' first.",
        "warn_no_reg": "No registered point cache found for index {0}. Evaluate the deformer first.",
        "warn_missing": "Plugin '{0}' could not be loaded for Maya {1}. Build it with 'python build.py' or check MAYA_PLUG_IN_PATH.",
        "msg_created": "Created {0}: {1}",
        "msg_connected": "Connected {0} -> {1}",
        "msg_disconnected": "Disconnected {0} from {1}",
        "msg_pad_created": "Built 2D controller pad '{0}' connected to '{1}'.",
        "msg_sel_target": "Selected target mesh '{0}'.",
        "msg_zeroed": "Reset unconnected blend weights to 0 on {0}.",
        "msg_solo": "Soloed blend target [{1}] on {0}.",
        "msg_rebound": "Triggered correspondence recompute on {0}",
        "msg_lm_added": "Added {0} landmark pair(s) to {1}[{2}]",
        "msg_lm_suggested": "Created {0} landmark locator pair(s): {1}",
        "msg_lm_applied": "Applied {0} landmark pair(s) to {1}[{2}]",
        "msg_lm_cleared": "Cleared landmarks on {0}[{1}]",
        "msg_baked": "Baked registered mesh: {0}",
        "menu_create": "Create",
        "menu_samples": "Samples",
        "menu_help": "Help",
        "menu_help_guide": "Usage Guide...",
        "help_win_title": "N-Way Blender - Usage Guide",
        "close": "Close",
        "help_detail": (
            "N-Way Blender - Usage Guide\n"
            "===========================\n\n"
            "1. Creating nwayBlender\n"
            "  - Select one or more source blend meshes (same OR different vertex counts/topologies).\n"
            "  - Shift-select the target (base) mesh last.\n"
            "  - Click 'Create nwayBlender'.\n"
            "  - Adjust Blend Weights sliders (0 = base, 1 = source; negative/above 1 extrapolates).\n\n"
            "2. Blending Settings\n"
            "  - Envelope: Overall blend factor (0 = base pose, 1 = full blend).\n"
            "  - Blend Mode: expSO+expSym (Lie SRL), quat+linear, logmatrix3, expSO+linear, or linear.\n"
            "  - Tet Mode: Element type used for volumetric ARAP reconstruction (face/edge/vertex/vface).\n"
            "  - Iteration: Local-global ARAP solver iterations.\n"
            "  - Area Weight: Weight elements by face/tet area.\n"
            "  - Rotation Consistency: Keep rotation branches continuous across elements.\n"
            "  - Global Rotation: Initial rotation offset (degrees) for debugging/blending.\n\n"
            "3. Automatic Mesh Correspondence (Cross-Topology)\n"
            "  - Correspondence Mode:\n"
            "    * auto: Uses exactIndex when topologies match, otherwise nonRigidICP.\n"
            "    * nonRigidICP: Non-rigid ARAP Iterative Closest Point registration.\n"
            "    * closestPoint: Direct closest-surface projection.\n"
            "    * uvSpace: Match vertices via UV coordinates.\n"
            "    * exactIndex: 1-to-1 vertex index matching (same topology only).\n"
            "  - Pre-Align Mode: none, centroid, centroid+scale, rigidICP, or similarityICP.\n"
            "  - Keep Target Pose: Preserve the source mesh's pose/scale during registration.\n"
            "  - Live Surface Tracking: Re-project correspondence as source meshes animate.\n"
            "  - ICP Iterations / ARAP Stiffness / Normal Threshold / Landmark Weight:\n"
            "    Tune registration iterations, smoothness, normal filtering, and landmark pull.\n"
            "  - Recompute Correspondence: Manually re-run registration.\n\n"
            "4. Semi-Auto Landmarks & Inspection\n"
            "  - Suggest LM: Creates blue base locators and surface-constrained red target locators.\n"
            "    Move the red locators along the source surface, then click 'Apply LM'.\n"
            "  - +LM (Sel): Add explicit vertex pairs by selecting corresponding vertices on both meshes.\n"
            "    (Enable Track Selection Order in Maya prefs for multiple pairs at once.)\n"
            "  - Clear LM: Remove stored landmarks and locator group.\n"
            "  - Bake Reg: Duplicate the base mesh with the registered source vertex positions.\n\n"
            "5. Interactive Weight Controller\n"
            "  - Place handle transforms at polygon corners (one per blend shape) and a controller\n"
            "    locator inside the polygon.\n"
            "  - Select the handle transforms first, Shift-select the controller last, and click\n"
            "    'Create WeightController'.\n"
            "  - Choose the target nwayBlender node and click 'Connect'.\n"
            "  - Click 'Move Handle' to select the controller with the Move tool and drag it\n"
            "    across the polygon plane to blend smoothly using mean value coordinates.\n\n"
            "6. Tools\n"
            "  - Paint Weights: Paint per-vertex deformer influence.\n"
            "  - Energy Visualisation + Toggle Vertex Color: Show deformation energy as vertex colors."
        ),
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
        "menu_unkey_sample": "Release Sample Keys",
        "msg_keys_released": "Released animation keys on {0} item(s) and moved to frame {1}.",
        "msg_pad_centered": "Centered 2D controller pad locator '{0}' on {1}.",
        "msg_solo_pad": "Moved 2D controller pad locator '{0}' to corner [{1}] on {2}.",
        "warn_vis_off": "Enable 'Visualise Energy' on the nwayBlender node to see deformation energy vertex colors.",
        "warn_cycle_skip": "Skipped '{0}' because it is the deformer's own base geometry (would create a cycle).",
        "warn_dup_skip": "Skipped '{0}' because it is already connected as a blend source.",
        "warn_sel_order_off": "Selection order tracking is off (selectPref -trackSelectionOrder true); adding only 1 pair to avoid mismatching vertices.",
        "warn_wc_count_mismatch": "Corner count mismatch: '{0}' has {1} corner(s), '{2}' has {3} blend mesh(es). Connected {4} pair(s).",
        "warn_weights_locked": "Skipped {0} locked or externally driven blendWeight plug(s) on {1}.",
        "msg_preset_skipped": "Skipped locked/connected attribute '{0}' when applying preset on {1}.",
    },
    "ja": {
        "title": "N-Way Blender",
        "how_title": "使い方",
        "how_body": (
            "1. ブレンド元メッシュ（同一・異トポロジどちらも可）を選択します。\n"
            "2. 最後に変形対象（ベース）メッシュを Shift+選択し、「nwayBlender を作成」を押します。\n"
            "3. ブレンドウェイトを調整するか、WeightController の「操作ハンドル」をドラッグします。\n"
            "4. 異トポロジメッシュは自動対応付けされます。半自動調整は「LM提案」→\n"
            "   赤いターゲット側ロケーター移動 →「LM適用」を使ってください。"
        ),
        "create_nway": "nwayBlender を作成",
        "create_wc": "WeightController を作成",
        "paint": "ウェイトペイント",
        "vcol": "頂点カラー表示切替",
        "open_sample_btn": "サンプルシーンを開く",
        "refresh": "更新",
        "lang_btn": "EN",
        "sel_target": "対象選択",
        "select": "選択",
        "add_mesh": "選択追加",
        "build_pad": "2Dコントローラ自動作成",
        "zero_weights": "全ウェイトを 0 にリセット",
        "center_pad": "パッド中央へ",
        "paint_card": "ウェイトペイント",
        "solo": "Solo",
        "sel_one": "選択",
        "delete": "削除",
        "remove": "解除",
        "connect_nway": "接続先 N-Way:",
        "connect_btn": "接続",
        "disconnect_btn": "切断",
        "move_handle": "操作ハンドル",
        "sec_basic": "ブレンド設定",
        "sec_corr": "メッシュ対応付け（自動・半自動）",
        "sec_weights": "ブレンドウェイト",
        "sec_vis": "エネルギー可視化",
        "sec_wc": "Weight Controller 一覧",
        "rebind": "対応を再計算",
        "add_lm": "+LM (選択)",
        "suggest_lm": "LM提案",
        "apply_lm": "LM適用",
        "clear_lm": "LM消去",
        "bake_reg": "登録メッシュ作成",
        "badge_same": "同一: {0}v",
        "badge_mapped": "自動対応: {0}v -> {1}v",
        "badge_lm": "LM: {0}",
        "presets": "プリセット:",
        "p_lie": "Lie (SRL)",
        "p_quat": "四元数+線形",
        "p_log3": "Log GL(3)",
        "p_linear": "線形",
        "empty": "シーン内に nwayBlender / weightController ノードがありません。",
        "sel_none": "選択中: なし（ブレンド元メッシュ → 最後にベース対象メッシュを選択）",
        "sel_one_msg": "選択中: {0}（最後にベース対象メッシュを Shift+選択）",
        "sel_ready": "準備完了: ブレンド元 ({0}個)  →  ベース対象 = {1}",
        "card_conn": "ブレンド元: {0}個  →  ベース対象: {1}",
        "warn_sel_nway": "ブレンド元メッシュを選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_sel_wc": "頂点ハンドルを選択し、最後にコントローラを Shift+選択してください。",
        "warn_sel_lm": "ベースメッシュとブレンド元メッシュの対応頂点をそれぞれ選択してください。",
        "warn_no_target": "{0} に対象メッシュが接続されていません。",
        "warn_pad_min": "2D コントローラパッドの作成には {0} に 2 個以上のブレンドメッシュが必要です。",
        "warn_no_lm_grp": "インデックス {0} のランドマークグループが見つかりません。先に「LM提案」を押してください。",
        "warn_no_reg": "インデックス {0} の登録済み頂点キャッシュがありません。先にデフォーマを評価してください。",
        "warn_missing": "プラグイン '{0}' を Maya {1} で読み込めませんでした。'python build.py' でビルドするか MAYA_PLUG_IN_PATH を確認してください。",
        "msg_created": "{0} を作成しました: {1}",
        "msg_connected": "{0} を {1} に接続しました",
        "msg_disconnected": "{0} と {1} の接続を解除しました",
        "msg_pad_created": "2D コントローラパッド '{0}' を作成し '{1}' に接続しました。",
        "msg_sel_target": "ベース対象メッシュ '{0}' を選択しました。",
        "msg_zeroed": "{0} の未接続ブレンドウェイトをすべて 0 にリセットしました。",
        "msg_solo": "{0} のブレンドターゲット [{1}] を Solo 表示にしました。",
        "msg_rebound": "{0} の対応再計算を実行しました",
        "msg_lm_added": "{1}[{2}] に {0} 組のランドマークを追加しました",
        "msg_lm_suggested": "{0} 組のランドマークロケーターを作成しました: {1}",
        "msg_lm_applied": "{1}[{2}] に {0} 組のランドマークを適用しました",
        "msg_lm_cleared": "{0}[{1}] のランドマークを消去しました",
        "msg_baked": "登録済みメッシュを作成しました: {0}",
        "menu_create": "Create",
        "menu_samples": "サンプル",
        "menu_help": "ヘルプ",
        "menu_help_guide": "使い方ガイド...",
        "help_win_title": "N-Way Blender - 使い方ガイド",
        "close": "閉じる",
        "help_detail": (
            "N-Way Blender - 使い方ガイド\n"
            "============================\n\n"
            "1. nwayBlender の作成\n"
            "  - ブレンド元の形状メッシュを 1 つ以上選択します（同一トポロジ・異トポロジ両対応）。\n"
            "  - 最後に Shift キーを押しながら変形対象（ベース）メッシュを選択します。\n"
            "  - 「nwayBlender を作成」をクリックします。\n"
            "  - ブレンドウェイトのスライダーで形状をブレンドします（負値や 1 以上で外挿）。\n\n"
            "2. ブレンド設定\n"
            "  - Envelope: 全体の適用率（0 = 元形状、1 = 最大変形）。\n"
            "  - Blend Mode: expSO+expSym (Lie SRL)、quat+linear、logmatrix3、expSO+linear、linear。\n"
            "  - Tet Mode: ARAP 再構成に使う四面体要素の種類（face/edge/vertex/vface）。\n"
            "  - Iteration: ARAP ソルバーの反復回数。\n"
            "  - Area Weight: 要素の面積に応じた重み付けを行います。\n"
            "  - Rotation Consistency: 要素間の回転分岐を連続に保ちます。\n"
            "  - Global Rotation: 初期回転オフセット（度数法）。\n\n"
            "3. 自動メッシュ対応付け（異トポロジ）\n"
            "  - Correspondence Mode:\n"
            "    * auto: トポロジが一致すれば exactIndex、異なれば nonRigidICP。\n"
            "    * nonRigidICP: 非剛体 ARAP ICP による位置合わせ。\n"
            "    * closestPoint: 最近傍サーフェスへの直接投影。\n"
            "    * uvSpace: UV 座標を用いた対応付け。\n"
            "    * exactIndex: 頂点インデックスの 1 対 1 対応（同一トポロジ専用）。\n"
            "  - Pre-Align Mode: 事前アライメント（none / centroid / centroid+scale / rigidICP / similarityICP）。\n"
            "  - Keep Target Pose: ターゲット側のポーズ・スケールを保持して登録します。\n"
            "  - Live Surface Tracking: ソース形状が動くときに追従して再投影します。\n"
            "  - ICP Iterations / ARAP Stiffness / Normal Threshold / Landmark Weight:\n"
            "    反復回数・剛性・法線フィルタ・ランドマーク拘束の強さを調整します。\n"
            "  - 対応を再計算: 対応付けを手動で再計算します。\n\n"
            "4. 半自動ランドマークと確認\n"
            "  - LM提案: 青（ベース側）と赤（ターゲット表面拘束）のロケーターペアを生成します。\n"
            "    赤いロケーターを表面上で動かしてから「LM適用」を押してください。\n"
            "  - +LM (選択): 両メッシュの対応頂点を直接選択してランドマークペアを追加します。\n"
            "    （複数組を一度に追加する場合は Maya の「選択順序のトラッキング」を有効にしてください。）\n"
            "  - LM消去: 保存済みランドマークとロケーターグループを削除します。\n"
            "  - 登録メッシュ作成: 対応付け結果をベースと同じトポロジのメッシュとして複製します。\n\n"
            "5. Weight Controller による対話操作\n"
            "  - 各ブレンド形状に対応する頂点ハンドルを多角形の角に配置し、操作用コントローラを置きます。\n"
            "  - 頂点ハンドル → 最後にコントローラの順に選択して「WeightController を作成」を押します。\n"
            "  - 接続先の nwayBlender を選んで「接続」をクリックします。\n"
            "  - 「操作ハンドル」を押してコントローラをドラッグすると平均値座標でブレンドされます。\n\n"
            "6. 補助ツール\n"
            "  - ウェイトペイント: 頂点ごとの影響度をペイントします。\n"
            "  - エネルギー可視化 + 頂点カラー表示切替: 変形エネルギーを頂点カラーで表示します。"
        ),
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
        "menu_unkey_sample": "サンプルのキー解除",
        "msg_keys_released": "{0} 件のアニメーションキーを解除しフレーム {1} へ移動しました。",
        "msg_pad_centered": "{1} の 2D コントローラ '{0}' を中央へ移動しました。",
        "msg_solo_pad": "{2} の 2D コントローラ '{0}' を角 [{1}] へ移動しました。",
        "warn_vis_off": "変形エネルギーを頂点カラーで表示するには nwayBlender の「エネルギー可視化」をオンにしてください。",
        "warn_cycle_skip": "'{0}' はデフォーマ自身のベース形状のためスキップしました（サイクル防止）。",
        "warn_dup_skip": "'{0}' はすでにブレンド元として接続されているためスキップしました。",
        "warn_sel_order_off": "選択順序のトラッキングが無効なため（selectPref -trackSelectionOrder true）、頂点の取り違えを防ぐために 1 組のみ追加しました。",
        "warn_wc_count_mismatch": "頂点数が一致しません: '{0}' は {1} 角、'{2}' は {3} 個のブレンドメッシュがあります（{4} 組を接続しました）。",
        "warn_weights_locked": "{1} のロックまたは外部接続された blendWeight {0} 個をスキップしました。",
        "msg_preset_skipped": "{1} へのプリセット適用時にロック／接続済みの属性 '{0}' をスキップしました。",
    },
}

_ANN = {
    "en": {
        "refresh": "Reload the list of nwayBlender and weightController nodes in the scene.",
        "lang_btn": "Switch UI language between English and Japanese.",
        "help_btn": "Open the detailed usage and parameter guide.",
        "create_nway": "Create an nwayBlender node (select source blend meshes first, then Shift-select base mesh).",
        "create_wc": "Create a weightController node (select corner handle transforms first, then controller last).",
        "paint": "Open the Paint Attributes tool for the deformer's per-vertex weights.",
        "vcol": "Toggle mesh vertex color display to inspect energy visualisation.",
        "open_sample_btn": "Open the bundled interactive sample scene.",
        "move_handle": "Select this WeightController's draggable handle transform with the Move tool active.",
        "wc_target": "Choose which nwayBlender node receives weights from this WeightController.",
        "connect_btn": "Connect this WeightController's outputs to the selected nwayBlender's blendWeight inputs.",
        "disconnect_btn": "Disconnect this WeightController from the selected nwayBlender to edit sliders manually.",
        "sel_target": "Select the deformed base target mesh in Object Mode.",
        "select": "Select this nwayBlender node in Maya.",
        "add_mesh": "Attach currently selected mesh(es) as additional blend sources.",
        "build_pad": "Automatically build a 2D polygon WeightController pad next to the base mesh and connect it.",
        "zero_weights": "Set all unconnected blend weights on this node to 0.0 (or center the 2D pad locator).",
        "center_pad": "Move the connected 2D WeightController locator to the centroid of its corners.",
        "paint_card": "Open Paint Weights specifically targeting this nwayBlender node.",
        "solo": "Solo this target (moves the 2D WeightController locator to its corner if pad-driven).",
        "sel_one": "Select this blend source mesh in Object Mode.",
        "delete": "Delete this node from the scene.",
        "remove": "Disconnect and remove this blend source mesh and its landmark group.",
        "p_lie": "Preset: expSO+expSym (Lie SRL) blending mode.",
        "p_quat": "Preset: quat+linear blending mode.",
        "p_log3": "Preset: logmatrix3 (Log GL(3)) blending mode.",
        "p_linear": "Preset: linear matrix blending mode.",
        "envelope": "Global blend weight of the deformer (0 = base pose, 1 = full blend).",
        "blendMode": "Matrix interpolation method: expSO+expSym, logmatrix3, quat+linear, expSO+linear, or linear.",
        "tetMode": "Tetrahedral element type used for ARAP reconstruction (face/edge/vertex/vface).",
        "iteration": "Number of local-global ARAP solver iterations per evaluation.",
        "areaWeighted": "Weight tetrahedra proportionally to their area/volume.",
        "anchorMode": "How disconnected secondary shells behave when blending: rest (fixed) or followTargets.",
        "rotationConsistency": "Keep rotation interpolation branches consistent across elements.",
        "initRotation": "Global initial rotation offset (degrees).",
        "correspondenceMode": "How vertices are matched: auto, nonRigidICP, closestPoint, uvSpace, or exactIndex.",
        "preAlignMode": "Initial rigid/similarity alignment before registration.",
        "keepTargetPose": "Preserve the source mesh's pose and scale during registration.",
        "liveSurfaceTracking": "Continuously re-project correspondence when source meshes deform/move.",
        "correspondenceIterations": "Number of Non-Rigid ARAP ICP iterations.",
        "correspondenceStiffness": "Smoothness stiffness used during Non-Rigid ARAP ICP registration.",
        "normalThreshold": "Reject closest-point pairs whose normals disagree (dot product threshold).",
        "landmarkWeight": "Constraint strength pulling registered vertices toward landmark pairs.",
        "rebind": "Recompute mesh correspondence using the current settings and landmarks.",
        "blend_weight": "Blend weight for this shape (0 = base, 1 = full source; extrapolates outside [0, 1]).",
        "add_lm": "Add landmark pair(s) from currently selected vertices on base and source meshes.",
        "suggest_lm": "Create blue base locators and red surface-constrained target locators for semi-auto alignment.",
        "apply_lm": "Read the current landmark locator positions and apply them as barycentric constraints.",
        "clear_lm": "Clear stored landmarks and delete the locator group for this blend source.",
        "bake_reg": "Duplicate the base mesh with the registered source vertex positions for inspection/sculpting.",
        "visualiseEnergy": "Write deformation energy values to mesh vertex colors.",
        "visualisationMultiplier": "Scale multiplier for vertex color energy visualisation intensity.",
    },
    "ja": {
        "refresh": "シーン内の nwayBlender / weightController ノード一覧を更新します。",
        "lang_btn": "UI 表示言語を英語 / 日本語で切り替えます。",
        "help_btn": "詳しい使い方とパラメータ解説ウィンドウを開きます。",
        "create_nway": "nwayBlender を作成します（ブレンド元メッシュ → ベースメッシュの順に選択）。",
        "create_wc": "weightController を作成します（頂点ハンドル群 → 操作コントローラの順に選択）。",
        "paint": "対象メッシュのデフォーマウェイトをペイントするツールを開きます。",
        "vcol": "エネルギー可視化を確認するためのメッシュ頂点カラー表示を切り替えます。",
        "open_sample_btn": "同梱のインタラクティブサンプルシーンを開きます。",
        "move_handle": "この WeightController の操作用ハンドルを選択し、移動ツールに切り替えます。",
        "wc_target": "この WeightController の出力を接続する nwayBlender ノードを選びます。",
        "connect_btn": "選択中の nwayBlender の blendWeight に出力を接続します。",
        "disconnect_btn": "WeightController と nwayBlender の接続を解除して手動スライダー操作に戻します。",
        "sel_target": "変形対象のベースメッシュをオブジェクトモードで選択します。",
        "select": "この nwayBlender ノードを選択します。",
        "add_mesh": "現在選択中のメッシュをブレンド元として追加します。",
        "build_pad": "ベースメッシュ横に 2D 多角形 WeightController パッドを自動生成して接続します。",
        "zero_weights": "未接続のブレンドウェイトをすべて 0.0 にリセットします（パッド接続時は中央へ移動）。",
        "center_pad": "接続中の 2D WeightController ロケーターを全頂点の中央へ移動します。",
        "paint_card": "この nwayBlender ノードを対象にウェイトペイントツールを開きます。",
        "solo": "このターゲットを Solo 表示にします（パッド接続時は対応する角へ移動）。",
        "sel_one": "このブレンド元メッシュをオブジェクトモードで選択します。",
        "delete": "このノードをシーンから削除します。",
        "remove": "このブレンド元メッシュとランドマークグループを解除します。",
        "p_lie": "プリセット: expSO+expSym (Lie SRL) 補間。",
        "p_quat": "プリセット: quat+linear（四元数＋線形）補間。",
        "p_log3": "プリセット: logmatrix3 (Log GL(3)) 補間。",
        "p_linear": "プリセット: linear（線形）補間。",
        "envelope": "デフォーマ全体の適用率（0 = 元形状、1 = 最大ブレンド）。",
        "blendMode": "変換行列の補間方式（expSO+expSym / logmatrix3 / quat+linear / expSO+linear / linear）。",
        "tetMode": "ARAP 再構成に使用する四面体要素の種類（face/edge/vertex/vface）。",
        "iteration": "ARAP ソルバーの反復回数。",
        "areaWeighted": "要素の面積に比例して重み付けします。",
        "anchorMode": "非連結の別シェルに対するアンカー挙動（rest: 固定 / followTargets: ターゲット追従）。",
        "rotationConsistency": "要素間の回転分岐を連続に保ち、急な反転を抑えます。",
        "initRotation": "全体の初期回転オフセット（度数法）。",
        "correspondenceMode": "頂点対応付け方式（auto / nonRigidICP / closestPoint / uvSpace / exactIndex）。",
        "preAlignMode": "登録前に行う事前アライメント方式。",
        "keepTargetPose": "ソースメッシュの姿勢とスケールを保持します。",
        "liveSurfaceTracking": "ソース形状の移動・変形に合わせて対応付けを追従更新します。",
        "correspondenceIterations": "非剛体 ARAP ICP の反復回数。",
        "correspondenceStiffness": "非剛体 ARAP ICP 登録時の剛性（滑らかさ）。",
        "normalThreshold": "法線の向きが合わない近傍点ペアを除外する閾値（内積）。",
        "landmarkWeight": "ランドマークペアへ引き寄せる拘束の強さ。",
        "rebind": "現在の設定とランドマークを使って対応付けを再計算します。",
        "blend_weight": "この形状のブレンドウェイト（0 = ベース、1 = ターゲット、範囲外は外挿）。",
        "add_lm": "ベースとターゲットで選択した頂点からランドマークペアを追加します。",
        "suggest_lm": "半自動調整用の青（ベース）＋赤（表面拘束ターゲット）ロケーターを生成します。",
        "apply_lm": "現在のロケーター位置を読み取り、重心座標ランドマークとして適用します。",
        "clear_lm": "保存済みランドマークとロケーターグループを消去します。",
        "bake_reg": "対応付け結果をベースと同じトポロジのメッシュとして複製します（確認・手修正用）。",
        "visualiseEnergy": "変形エネルギーをメッシュの頂点カラーに出力します。",
        "visualisationMultiplier": "エネルギー可視化の明るさ倍率。",
    },
}

_LBL = {
    "en": {
        "envelope": "Envelope",
        "blendMode": "Blend Mode",
        "tetMode": "Tet Mode",
        "iteration": "Iteration",
        "areaWeighted": "Area Weight",
        "anchorMode": "Anchor Mode",
        "rotationConsistency": "Rotation Consistency",
        "initRotation": "Global Rotation",
        "correspondenceMode": "Correspondence Mode",
        "preAlignMode": "Pre-Align Mode",
        "keepTargetPose": "Keep Target Pose",
        "liveSurfaceTracking": "Live Surface Tracking",
        "correspondenceIterations": "ICP Iterations",
        "correspondenceStiffness": "ARAP Stiffness",
        "normalThreshold": "Normal Threshold",
        "landmarkWeight": "Landmark Weight",
        "visualiseEnergy": "Visualise Energy",
        "visualisationMultiplier": "Multiplier",
    },
    "ja": {
        "envelope": "エンベロープ",
        "blendMode": "補間方式",
        "tetMode": "四面体要素",
        "iteration": "反復回数",
        "areaWeighted": "面積重み",
        "anchorMode": "アンカー方式",
        "rotationConsistency": "回転整合性",
        "initRotation": "全体回転オフセット",
        "correspondenceMode": "対応付け方式",
        "preAlignMode": "事前位置合わせ",
        "keepTargetPose": "ターゲット姿勢保持",
        "liveSurfaceTracking": "ライブ追従",
        "correspondenceIterations": "ICP 反復回数",
        "correspondenceStiffness": "ICP 剛性",
        "normalThreshold": "法線閾値",
        "landmarkWeight": "LM 拘束の重み",
        "visualiseEnergy": "エネルギー可視化",
        "visualisationMultiplier": "表示倍率",
    },
}


def _script_dir():
    try:
        return os.path.dirname(os.path.abspath(__file__))
    except Exception:
        return ""


def _maya_version():
    try:
        return str(cmds.about(version=True)).split()[0]
    except Exception:
        return ""


def _add_local_plugin_paths():
    base = _script_dir()
    if not base:
        return []
    root = os.path.dirname(base) if os.path.basename(base).lower() == str("scripts") else base
    ver = _maya_version()
    candidates = [os.path.join(root, str("plug-ins"), str(ver))] if ver else []
    candidates += [os.path.join(root, str("plug-ins")), root]
    existing = [p for p in candidates if os.path.isdir(p)]
    env_key = str("MAYA_PLUG_IN_PATH")
    parts = [p for p in os.environ.get(env_key, str("")).split(os.pathsep) if p]
    changed = False
    for p in existing:
        if p not in parts:
            parts.insert(0, p)
            changed = True
    if changed:
        os.environ[env_key] = os.pathsep.join(parts)
    return existing


def _get_lang():
    if cmds.optionVar(exists=OPT_LANG):
        val = cmds.optionVar(query=OPT_LANG)
        if val in _TEXT:
            return val
    try:
        if str(cmds.about(uiLanguage=True)).lower().startswith("ja"):
            return "ja"
    except Exception:
        pass
    return "en"


def _ensure_plugin_loaded(plugin_name, quiet=False):
    for c in (plugin_name, plugin_name + ".py"):
        try:
            if cmds.pluginInfo(c, query=True, loaded=True):
                return True
        except Exception:
            pass
    paths = _add_local_plugin_paths()
    try:
        cmds.loadPlugin(plugin_name, quiet=True)
        return True
    except Exception:
        pass
    for d in paths:
        for ext in (".mll", ".bundle", ".so", ".py"):
            fp = os.path.join(d, str(plugin_name + ext))
            if os.path.isfile(fp):
                try:
                    cmds.loadPlugin(fp, quiet=True)
                    return True
                except Exception:
                    pass
    if not quiet:
        cmds.warning(_TEXT[_get_lang()]["warn_missing"].format(plugin_name, _maya_version()))
    return False


def _notify(msg):
    try:
        if not cmds.about(batch=True):
            cmds.inViewMessage(amg=msg, pos="topCenter", fade=True, fadeStayTime=1800)
    except Exception:
        pass
    print(msg)


def _get_mesh_shape(node):
    if not node or not cmds.objExists(node):
        return None
    if cmds.nodeType(node) == "mesh":
        return node
    shapes = cmds.listRelatives(node, shapes=True, noIntermediate=True, type="mesh", fullPath=True) or []
    return shapes[0] if shapes else None


def _get_transform_from_node(node):
    if not node or not cmds.objExists(node):
        return None
    if cmds.nodeType(node) == "transform":
        return node
    parents = cmds.listRelatives(node, parent=True, type="transform", fullPath=True) or []
    return parents[0] if parents else None


def _get_dag_path(node):
    sel = OpenMaya.MSelectionList()
    sel.add(node)
    dag = OpenMaya.MDagPath()
    sel.getDagPath(0, dag)
    return dag


def _get_depend_node(node):
    sel = OpenMaya.MSelectionList()
    sel.add(node)
    obj = OpenMaya.MObject()
    sel.getDependNode(0, obj)
    return obj


def _get_base_geometry_mobject(deformer_node):
    """Return undeformed input[0].inputGeometry MObject from an nwayBlender node."""
    dep_obj = _get_depend_node(deformer_node)
    fn_dep = OpenMaya.MFnDependencyNode(dep_obj)
    in_plug = fn_dep.findPlug("input")
    elem = in_plug.elementByLogicalIndex(0)
    geom_attr = fn_dep.attribute("inputGeometry")
    geom_plug = elem.child(geom_attr)
    return geom_plug.asMObject()


def _get_base_rest_points(deformer_node):
    """Read local-space rest vertices of the base mesh fed into nwayBlender."""
    mesh_obj = _get_base_geometry_mobject(deformer_node)
    if mesh_obj.isNull():
        return []
    fn_mesh = OpenMaya.MFnMesh(mesh_obj)
    pts = OpenMaya.MPointArray()
    fn_mesh.getPoints(pts, OpenMaya.MSpace.kObject)
    return [(pts[i].x, pts[i].y, pts[i].z) for i in range(pts.length())]


def _get_base_transform(deformer_node):
    geoms = cmds.deformer(deformer_node, query=True, geometry=True) or []
    if not geoms:
        return None
    return _get_transform_from_node(geoms[0])


def _get_source_transform(deformer_node, idx):
    plug = "{0}.blendMesh[{1}]".format(deformer_node, idx)
    conns = cmds.listConnections(plug, source=True, destination=False, shapes=True) or []
    if not conns:
        return None
    return _get_transform_from_node(conns[0])


def _get_source_shape(deformer_node, idx):
    plug = "{0}.blendMesh[{1}]".format(deformer_node, idx)
    conns = cmds.listConnections(plug, source=True, destination=False, shapes=True) or []
    if not conns:
        return None
    return _get_mesh_shape(conns[0])


def _count_landmarks(deformer_node, idx):
    plug = "{0}.landmarkData[{1}]".format(deformer_node, idx)
    if not cmds.objExists(plug):
        return 0
    raw = cmds.getAttr(plug) or ""
    tokens = [t for t in raw.replace(",", " ").replace(";", " ").split() if ":" in t]
    return len(tokens)


def _landmark_group_name(deformer_node, idx):
    return "{0}_landmarks_idx{1}_grp".format(deformer_node, idx)


def _closest_point_on_segment(p, a, b):
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
    if len2 < 1e-24:
        return a, 0.0
    ap = (p[0] - a[0], p[1] - a[1], p[2] - a[2])
    t = (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2
    t = max(0.0, min(1.0, t))
    return (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]), t


def _dot(u, v):
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]


def _sub(u, v):
    return (u[0] - v[0], u[1] - v[1], u[2] - v[2])


def _dist2(u, v):
    dx = u[0] - v[0]
    dy = u[1] - v[1]
    dz = u[2] - v[2]
    return dx * dx + dy * dy + dz * dz


def _closest_point_on_triangle(p, a, b, c):
    """Exact two-sided closest point on triangle (a, b, c), returning (pt, (b0, b1, b2))."""
    ab = _sub(b, a)
    ac = _sub(c, a)
    cx = ab[1] * ac[2] - ab[2] * ac[1]
    cy = ab[2] * ac[0] - ab[0] * ac[2]
    cz = ab[0] * ac[1] - ab[1] * ac[0]
    if cx * cx + cy * cy + cz * cz < 1e-24:
        q0, t0 = _closest_point_on_segment(p, a, b)
        q1, t1 = _closest_point_on_segment(p, b, c)
        q2, t2 = _closest_point_on_segment(p, c, a)
        d0, d1, d2 = _dist2(p, q0), _dist2(p, q1), _dist2(p, q2)
        if d0 <= d1 and d0 <= d2:
            return q0, (1.0 - t0, t0, 0.0)
        if d1 <= d2:
            return q1, (0.0, 1.0 - t1, t1)
        return q2, (t2, 0.0, 1.0 - t2)

    ap = _sub(p, a)
    d1 = _dot(ab, ap)
    d2 = _dot(ac, ap)
    if d1 <= 0.0 and d2 <= 0.0:
        return a, (1.0, 0.0, 0.0)

    bp = _sub(p, b)
    d3 = _dot(ab, bp)
    d4 = _dot(ac, bp)
    if d3 >= 0.0 and d4 <= d3:
        return b, (0.0, 1.0, 0.0)

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        v = d1 / (d1 - d3) if abs(d1 - d3) > 1e-24 else 0.0
        return (a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]), (1.0 - v, v, 0.0)

    cp = _sub(p, c)
    d5 = _dot(ab, cp)
    d6 = _dot(ac, cp)
    if d6 >= 0.0 and d5 <= d6:
        return c, (0.0, 0.0, 1.0)

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        w = d2 / (d2 - d6) if abs(d2 - d6) > 1e-24 else 0.0
        return (a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]), (1.0 - w, 0.0, w)

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        denom = (d4 - d3) + (d5 - d6)
        w = (d4 - d3) / denom if abs(denom) > 1e-24 else 0.0
        bc = _sub(c, b)
        return (b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]), (0.0, 1.0 - w, w)

    denom = 1.0 / (va + vb + vc)
    v = vb * denom
    w = vc * denom
    u = 1.0 - v - w
    return (
        u * a[0] + v * b[0] + w * c[0],
        u * a[1] + v * b[1] + w * c[1],
        u * a[2] + v * b[2] + w * c[2],
    ), (u, v, w)


def _world_to_local_point(world_pt, transform_node):
    if not transform_node or not cmds.objExists(transform_node):
        return world_pt
    dag = _get_dag_path(transform_node)
    inv_m = dag.inclusiveMatrixInverse()
    mp = OpenMaya.MPoint(world_pt[0], world_pt[1], world_pt[2]) * inv_m
    return (mp.x, mp.y, mp.z)


def _local_to_world_point(local_pt, transform_node):
    if not transform_node or not cmds.objExists(transform_node):
        return local_pt
    dag = _get_dag_path(transform_node)
    m = dag.inclusiveMatrix()
    mp = OpenMaya.MPoint(local_pt[0], local_pt[1], local_pt[2]) * m
    return (mp.x, mp.y, mp.z)


def _farthest_point_sample(pts, count):
    n = len(pts)
    if n == 0 or count <= 0:
        return []
    count = min(count, n)
    cx = sum(p[0] for p in pts) / float(n)
    cy = sum(p[1] for p in pts) / float(n)
    cz = sum(p[2] for p in pts) / float(n)
    first = max(range(n), key=lambda i: _dist2(pts[i], (cx, cy, cz)))
    chosen = [first]
    min_d2 = [_dist2(pts[i], pts[first]) for i in range(n)]
    for _ in range(1, count):
        nxt = max(range(n), key=lambda i: min_d2[i])
        chosen.append(nxt)
        pn = pts[nxt]
        for i in range(n):
            d2 = _dist2(pts[i], pn)
            if d2 < min_d2[i]:
                min_d2[i] = d2
    return chosen


def _set_locator_color(loc_transform, color_index):
    shapes = cmds.listRelatives(loc_transform, shapes=True, fullPath=True) or []
    for s in shapes:
        try:
            cmds.setAttr(s + ".overrideEnabled", True)
            cmds.setAttr(s + ".overrideColor", color_index)
        except Exception:
            pass


def _safe_attr_ctrl(node, attr, label, ann=""):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        if ann:
            cmds.attrControlGrp(label=label, attribute=plug, annotation=ann)
        else:
            cmds.attrControlGrp(label=label, attribute=plug)


def _set_if_free(plug, value):
    if not cmds.objExists(plug):
        return False
    try:
        if not cmds.getAttr(plug, settable=True):
            return False
        cmds.setAttr(plug, value)
        return True
    except Exception:
        return False


def _safe_slider(node, attr, label, mn, mx, ann="", field_min=None, field_max=None):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cur = None
        try:
            cur = float(cmds.getAttr(plug))
        except Exception:
            cur = None
        fmn = mn if field_min is None else field_min
        fmx = max(mx * 10.0, 100.0) if field_max is None else field_max
        slider_max = max(float(mx), float(cur) * 1.5) if (cur is not None and cur > mx) else mx
        kw = {
            "label": label,
            "attribute": plug,
            "minValue": mn,
            "maxValue": slider_max,
            "fieldMinValue": fmn,
            "fieldMaxValue": fmx,
            "columnWidth3": (165, 65, 155),
        }
        if ann:
            kw["annotation"] = ann
        cmds.attrFieldSliderGrp(**kw)


def _toggle_vertex_colors(warn_cb=None):
    sel = cmds.ls(selection=True, long=True, objectsOnly=True) or []
    shapes = []
    for s in sel:
        sh = _get_mesh_shape(s)
        if sh and sh not in shapes:
            shapes.append(sh)
    nway_nodes = (cmds.ls(type="nwayBlender") or []) if cmds.pluginInfo("nwayBlender", query=True, loaded=True) else []
    if not shapes:
        for n in nway_nodes:
            for g in (cmds.deformer(n, query=True, geometry=True) or []):
                sh = _get_mesh_shape(g)
                if sh and sh not in shapes:
                    shapes.append(sh)
    if not shapes:
        return False
    turned_on = False
    cmds.undoInfo(openChunk=True)
    try:
        for shape in shapes:
            cur = bool(cmds.getAttr(shape + ".displayColors"))
            cmds.setAttr(shape + ".displayColors", not cur)
            if not cur:
                turned_on = True
                try:
                    cmds.polyOptions(shape, colorShadedDisplay=True, colorMaterialChannel="emission")
                except Exception:
                    pass
        if turned_on and nway_nodes:
            any_vis = False
            for n in nway_nodes:
                if cmds.objExists(n + ".visualiseEnergy"):
                    try:
                        if bool(cmds.getAttr(n + ".visualiseEnergy")):
                            any_vis = True
                            break
                    except Exception:
                        pass
            if not any_vis:
                enabled_any = False
                for n in nway_nodes:
                    if _set_if_free(n + ".visualiseEnergy", True):
                        enabled_any = True
                if not enabled_any and warn_cb:
                    warn_cb()
    finally:
        cmds.undoInfo(closeChunk=True)
    return turned_on


class UI_NwayBlender(object):
    uiID = "NwayBlender"
    title = "NwayBlenderPlugin"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        self._how_collapsed = False
        self._sel_status_ctrl = None
        self._refresh_pending = False
        self._lang_pending = False
        self._collapsed_cards = {}
        self._cards = {}
        _ensure_plugin_loaded("nwayBlender", quiet=True)
        _ensure_plugin_loaded("weightController", quiet=True)
        self._wc_menus = {}
        if not cmds.about(batch=True):
            self._build_window()

    def _require_node(self, node):
        if node and cmds.objExists(node):
            return True
        self.updateUI()
        return False

    def _resolve_create_selection(self):
        sel = cmds.ls(selection=True, type="transform", long=True) or []
        meshes = [t for t in sel if _get_mesh_shape(t)]
        if not meshes:
            return [], None, "none"
        if len(meshes) == 1:
            return [], meshes[0], "target_only"
        return meshes[:-1], meshes[-1], "ready"

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _ann(self, key):
        return _ANN[self.lang][key]

    def _lbl(self, key):
        return _LBL[self.lang][key]

    def getHelpText(self):
        return self._tr("help_detail")

    def showHelp(self):
        text = self.getHelpText()
        if cmds.about(batch=True):
            return text
        help_id = self.uiID + "HelpWin"
        if cmds.window(help_id, exists=True):
            cmds.deleteUI(help_id)
        win = cmds.window(help_id, title=self._tr("help_win_title"), widthHeight=(580, 560), sizeable=True)
        form = cmds.formLayout(numberOfDivisions=100)
        sf = cmds.scrollField(editable=False, wordWrap=True, text=text)
        btn = cmds.button(
            label=self._tr("close"),
            height=26,
            command=lambda _x, wid=help_id: cmds.deleteUI(wid) if cmds.window(wid, exists=True) else None,
        )
        cmds.formLayout(
            form,
            edit=True,
            attachForm=[
                (sf, "top", 6), (sf, "left", 6), (sf, "right", 6),
                (btn, "left", 6), (btn, "right", 6), (btn, "bottom", 6),
            ],
            attachControl=[(sf, "bottom", 6, btn)],
        )
        cmds.showWindow(win)
        return text

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(
            self.uiID,
            title=self._tr("title"),
            menuBar=True,
            widthHeight=(530, 700),
            sizeable=True,
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        cmds.menuItem(label="nwayBlender", annotation=self._ann("create_nway"), command=lambda _x: self.initPlugin("nwayBlender"))
        cmds.menuItem(label="weightController", annotation=self._ann("create_wc"), command=lambda _x: self.createWeightController())
        self._build_samples_menu()
        cmds.menu(label=self._tr("menu_help"), helpMenu=True, tearOff=True)
        cmds.menuItem(label=self._tr("menu_help_guide"), annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=4, adjustableColumn=1, columnAttach=[(1, "both", 2), (2, "both", 2), (3, "both", 2), (4, "both", 2)])
        cmds.text(label="<b>N-Way Blender</b>  (Maya 2014-2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, annotation=self._ann("refresh"), command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=64, annotation=self._ann("lang_btn"), command=lambda _x: self._toggle_lang())
        cmds.button(label="?", width=28, annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())
        cmds.setParent("..")

        cmds.frameLayout(
            label=self._tr("how_title"),
            collapsable=True,
            collapse=self._how_collapsed,
            collapseCommand=lambda: setattr(self, "_how_collapsed", True),
            expandCommand=lambda: setattr(self, "_how_collapsed", False),
            marginWidth=6,
            marginHeight=4,
        )
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        self._sel_status_ctrl = cmds.text(label="", align="left")
        self.updateSelectionStatus()

        cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(245, 245))
        cmds.button(
            label=self._tr("create_nway"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            annotation=self._ann("create_nway"),
            command=lambda _x: self.initPlugin("nwayBlender"),
        )
        cmds.button(
            label=self._tr("create_wc"),
            height=28,
            backgroundColor=(0.28, 0.48, 0.40),
            annotation=self._ann("create_wc"),
            command=lambda _x: self.createWeightController(),
        )
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=2, columnWidth2=(245, 245))
        cmds.button(label=self._tr("paint"), annotation=self._ann("paint"), command=lambda _x: self._paint_weights())
        cmds.button(label=self._tr("vcol"), annotation=self._ann("vcol"), command=lambda _x: _toggle_vertex_colors(lambda: cmds.warning(self._tr("warn_vis_off"))))
        cmds.setParent("..")

        cmds.separator(style="in", height=8)
        cmds.setParent(self._root)

        self._scroll = cmds.scrollLayout(childResizable=True, horizontalScrollBarThickness=0)
        self._parentLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        self.createUISet()

        cmds.formLayout(
            self._root,
            edit=True,
            attachForm=[
                (self._header, "top", 6), (self._header, "left", 6), (self._header, "right", 6),
                (self._scroll, "left", 4), (self._scroll, "right", 4), (self._scroll, "bottom", 6),
            ],
            attachControl=[(self._scroll, "top", 4, self._header)],
        )
        if not cmds.about(batch=True):
            for ev, cb in (
                ("SelectionChanged", lambda: self._on_selection_changed()),
                ("SceneOpened", lambda: self._on_scene_changed()),
                ("NewSceneOpened", lambda: self._on_scene_changed()),
                ("Undo", lambda: self.updateUI()),
                ("Redo", lambda: self.updateUI()),
                ("NameChanged", lambda: self.updateUI()),
            ):
                try:
                    cmds.scriptJob(event=[ev, cb], parent=win, protected=True)
                except Exception:
                    pass
        cmds.showWindow(win)

    def _on_selection_changed(self):
        self.updateSelectionStatus()
        self._sync_cards()

    def _sync_cards(self):
        if cmds.about(batch=True) or not self._cards:
            return
        active = set()
        for s in (cmds.ls(selection=True, long=True, objectsOnly=True) or []):
            try:
                near = (cmds.listHistory(s, pruneDagObjects=True) or []) + (cmds.listHistory(s, future=True, pruneDagObjects=True) or [])
            except Exception:
                near = []
            for h in near:
                if cmds.objExists(h) and cmds.nodeType(h) == "nwayBlender":
                    active.add(h)
        if active:
            for node, frame in self._cards.items():
                if cmds.frameLayout(frame, exists=True):
                    col = node not in active
                    cmds.frameLayout(frame, edit=True, collapse=col)
                    self._collapsed_cards[node] = col

    def _on_scene_changed(self):
        self.updateSelectionStatus()
        self.updateUI()

    def updateSelectionStatus(self):
        sources, target, state = self._resolve_create_selection()
        if state == "none":
            msg = self._tr("sel_none")
        elif state == "target_only":
            msg = self._tr("sel_one_msg").format(target.rsplit("|", 1)[-1])
        else:
            msg = self._tr("sel_ready").format(len(sources), target.rsplit("|", 1)[-1])
        if not cmds.about(batch=True) and self._sel_status_ctrl:
            try:
                if cmds.text(self._sel_status_ctrl, exists=True):
                    cmds.text(self._sel_status_ctrl, edit=True, label=msg)
            except Exception:
                pass
        return msg

    def _has_samples(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return False
        return any(f.lower().endswith(".ma") for f in os.listdir(ex_dir))

    def _toggle_lang(self):
        self.lang = "ja" if self.lang == "en" else "en"
        cmds.optionVar(stringValue=(OPT_LANG, self.lang))
        if cmds.about(batch=True) or getattr(self, "_lang_pending", False):
            return
        self._lang_pending = True
        cmds.evalDeferred(self._rebuild_lang_now, lowestPriority=True)

    def _rebuild_lang_now(self):
        self._lang_pending = False
        self._build_window()
        if cmds.window(self.uiID + "HelpWin", exists=True):
            self.showHelp()

    def _examples_dir(self):
        try:
            return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), str("examples"))
        except Exception:
            return ""

    def _ordered_samples(self, ex_dir):
        files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
        preferred = "nwayBlender_weightController_sample.ma"
        if preferred in files:
            files.remove(preferred)
            files.insert(0, preferred)
        return files

    def _build_samples_menu(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return
        files = self._ordered_samples(ex_dir)
        if not files:
            return
        cmds.menu(label=self._tr("menu_samples"), tearOff=True)
        for fname in files:
            cmds.menuItem(label=fname, command=lambda _x, fn=fname: self.loadSampleScene(fn))
        cmds.menuItem(divider=True)
        cmds.menuItem(label=self._tr("menu_unkey_sample"), command=lambda _x: self.releaseSampleKeys())

    def releaseSampleKeys(self):
        targets = []
        seen = set()
        if cmds.pluginInfo("weightController", query=True, loaded=True):
            for wc in (cmds.ls(type="weightController") or []):
                for c in (cmds.listConnections(wc + ".locator", source=True, destination=False) or []):
                    lc = (cmds.ls(c, long=True) or [c])[0]
                    if lc not in seen:
                        seen.add(lc)
                        targets.append(lc)
        if cmds.pluginInfo("nwayBlender", query=True, loaded=True):
            for n in (cmds.ls(type="nwayBlender") or []):
                if n not in seen:
                    seen.add(n)
                    targets.append(n)
        if not targets:
            return 0
        t0 = cmds.playbackOptions(query=True, minTime=True)
        cmds.undoInfo(openChunk=True)
        try:
            cmds.currentTime(t0)
            cmds.cutKey(targets, clear=True)
            for t in targets:
                if cmds.nodeType(t) == "transform":
                    cmds.select(t, replace=True)
                    break
        finally:
            cmds.undoInfo(closeChunk=True)
        _notify(self._tr("msg_keys_released").format(len(targets), t0))
        return len(targets)

    def _focus_first_weight_controller(self):
        if not cmds.pluginInfo("weightController", query=True, loaded=True):
            return
        wcs = cmds.ls(type="weightController") or []
        if wcs:
            self.selectControllerHandle(wcs[0])

    def selectControllerHandle(self, wc):
        if not wc or not cmds.objExists(wc):
            return None
        conns = cmds.listConnections(wc + ".locator", source=True, destination=False) or []
        target = conns[0] if conns else wc
        cmds.select(target, replace=True)
        if not cmds.about(batch=True):
            try:
                cmds.setToolTo("Move")
            except Exception:
                pass
        return target

    def loadSampleScene(self, filename=None, force=False):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            cmds.warning(self._tr("warn_no_sample").format(filename or "examples/"))
            return None
        if filename is None:
            files = self._ordered_samples(ex_dir)
            if not files:
                cmds.warning(self._tr("warn_no_sample").format("*.ma"))
                return None
            filename = files[0]
        sample_path = os.path.join(ex_dir, str(filename))
        if not os.path.isfile(sample_path):
            cmds.warning(self._tr("warn_no_sample").format(sample_path))
            return None
        _ensure_plugin_loaded("nwayBlender", quiet=True)
        _ensure_plugin_loaded("weightController", quiet=True)
        if not force and not cmds.about(batch=True) and cmds.file(query=True, modified=True):
            res = cmds.confirmDialog(
                title=self._tr("title"),
                message=self._tr("confirm_sample").format(filename),
                button=["OK", "Cancel"],
                defaultButton="OK",
                cancelButton="Cancel",
                dismissString="Cancel",
            )
            if res != "OK":
                return None
        cmds.file(sample_path, open=True, force=True)
        self._focus_first_weight_controller()
        if cmds.window(self.uiID, exists=True):
            self.updateUI()
        return sample_path

    def _paint_weights(self, target_node=None):
        deformer_types = ["nwayBlender"]
        loaded_types = []
        for dt in deformer_types:
            try:
                if cmds.pluginInfo(dt, query=True, loaded=True):
                    loaded_types.append(dt)
                    cmds.makePaintable(dt, "weights", attrType="multiFloat", shapeMode="deformer")
            except Exception:
                pass
        chosen_dtype, chosen_node = None, None
        if target_node and cmds.objExists(target_node) and cmds.nodeType(target_node) in deformer_types:
            geoms = cmds.deformer(target_node, query=True, geometry=True) or []
            if geoms:
                parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
                cmds.select(parents[0] if parents else geoms[0], replace=True)
            chosen_dtype, chosen_node = cmds.nodeType(target_node), target_node
        if not chosen_node:
            sel = cmds.ls(selection=True, long=True) or []
            for s in sel:
                try:
                    hist = cmds.listHistory(s, pruneDagObjects=True) or []
                except Exception:
                    hist = []
                for h in hist:
                    nt = cmds.nodeType(h)
                    if nt in deformer_types:
                        chosen_dtype, chosen_node = nt, h
                        break
                if chosen_node:
                    break
        if not chosen_node:
            candidates = []
            for dt in loaded_types:
                for n in (cmds.ls(type=dt) or []):
                    candidates.append((dt, n))
            for dt, n in candidates:
                geoms = cmds.deformer(n, query=True, geometry=True) or []
                if geoms:
                    parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
                    sel_target = parents[0] if parents else geoms[0]
                    cmds.select(sel_target, replace=True)
                    chosen_dtype, chosen_node = dt, n
                    break
        if cmds.about(batch=True):
            return chosen_node
        try:
            if mel.eval('exists "ArtPaintAttrToolOptions"'):
                mel.eval("ArtPaintAttrToolOptions;")
            else:
                mel.eval('artAttrToolScript 3 "";')
            if chosen_dtype and chosen_node:
                try:
                    mel.eval(
                        'if (!`exists "artSetToolAndSelectAttr"`) source "artAttrCreateMenuItems.mel"; '
                        'artSetToolAndSelectAttr("artAttrCtx", "{0}.{1}.weights");'.format(chosen_dtype, chosen_node)
                    )
                except Exception:
                    pass
        except Exception as exc:
            cmds.warning(str(exc))
        return chosen_node

    def createUISet(self):
        self._wc_menus = {}
        self._cards = {}
        cmds.setParent(self._parentLayout)
        self._childLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        nway_nodes = (cmds.ls(type="nwayBlender") or []) if cmds.pluginInfo("nwayBlender", query=True, loaded=True) else []
        wc_nodes = (cmds.ls(type="weightController") or []) if cmds.pluginInfo("weightController", query=True, loaded=True) else []

        for node in nway_nodes:
            self._build_nway_card(node)

        if wc_nodes:
            cmds.setParent(self._childLayout)
            cmds.frameLayout(label=self._tr("sec_wc"), collapsable=True, collapse=False, marginWidth=6, marginHeight=6)
            cmds.columnLayout(adjustableColumn=True, rowSpacing=4)
            for wc in wc_nodes:
                h_conns = cmds.listConnections(wc + ".locator", source=True, destination=False) or []
                wc_label = "{0} ({1})".format(wc, h_conns[0]) if h_conns else wc
                cmds.rowLayout(numberOfColumns=6, adjustableColumn=3, columnWidth6=(92, 128, 92, 54, 54, 52))
                cmds.button(label=self._tr("move_handle"), backgroundColor=(0.22, 0.48, 0.42), annotation=self._ann("move_handle"), command=lambda _x, w=wc: self.selectControllerHandle(w))
                cmds.text(label=wc_label, align="left")
                om = cmds.optionMenu(label="", annotation=self._ann("wc_target"))
                if nway_nodes:
                    for nw in nway_nodes:
                        cmds.menuItem(label=nw)
                else:
                    cmds.menuItem(label="(none)")
                self._wc_menus[wc] = om
                cmds.button(label=self._tr("connect_btn"), annotation=self._ann("connect_btn"), command=lambda _x, w=wc: self._connect_wc(w))
                cmds.button(label=self._tr("disconnect_btn"), annotation=self._ann("disconnect_btn"), command=lambda _x, w=wc: self.disconnectWeightController(w))
                cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), annotation=self._ann("delete"), command=lambda _x, w=wc: self.deleteNode(w))
                cmds.setParent("..")
            cmds.setParent("..")
            cmds.setParent("..")

        if not nway_nodes and not wc_nodes:
            cmds.text(label=self._tr("empty"), align="center", height=40)
            if self._has_samples():
                cmds.button(label=self._tr("open_sample_btn"), height=26, annotation=self._ann("open_sample_btn"), command=lambda _x: self.loadSampleScene())

    def _build_nway_card(self, node):
        cmds.setParent(self._childLayout)
        is_col = self._collapsed_cards.get(node, False)
        card = cmds.frameLayout(
            label="{0}  [nwayBlender]".format(node),
            collapsable=True,
            collapse=is_col,
            collapseCommand=lambda n=node: self._collapsed_cards.__setitem__(n, True),
            expandCommand=lambda n=node: self._collapsed_cards.__setitem__(n, False),
            marginWidth=6,
            marginHeight=6,
        )
        self._cards[node] = card
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        base_tr = _get_base_transform(node)
        base_shape = _get_mesh_shape(base_tr) if base_tr else None
        base_vcount = cmds.polyEvaluate(base_shape, vertex=True) if base_shape else 0
        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        base_lbl = base_tr.rsplit("|", 1)[-1] if base_tr else "-"
        cmds.text(label=self._tr("card_conn").format(len(indices), base_lbl), align="left")

        cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(260, 190))
        cmds.button(
            label=self._tr("build_pad"),
            height=24,
            backgroundColor=(0.22, 0.48, 0.42),
            annotation=self._ann("build_pad"),
            command=lambda _x, n=node: self.buildAutoWeightController(n) if self._require_node(n) else None,
        )
        cmds.button(
            label=self._tr("add_mesh"),
            height=24,
            annotation=self._ann("add_mesh"),
            command=lambda _x, n=node: self.addBlendMeshes(n) if self._require_node(n) else None,
        )
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=4, columnWidth4=(100, 100, 120, 86))
        cmds.button(label=self._tr("sel_target"), annotation=self._ann("sel_target"), command=lambda _x, n=node: self.selectTargetMesh(n) if self._require_node(n) else None)
        cmds.button(label=self._tr("select"), annotation=self._ann("select"), command=lambda _x, n=node: cmds.select(n, replace=True) if self._require_node(n) else None)
        cmds.button(label=self._tr("paint_card"), annotation=self._ann("paint_card"), command=lambda _x, n=node: self._paint_weights(target_node=n) if self._require_node(n) else None)
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), annotation=self._ann("delete"), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=5, columnWidth5=(74, 86, 98, 86, 76))
        cmds.text(label=self._tr("presets"), align="left")
        cmds.button(label=self._tr("p_lie"), annotation=self._ann("p_lie"), command=lambda _x, n=node: self._apply_preset(n, 0))
        cmds.button(label=self._tr("p_quat"), annotation=self._ann("p_quat"), command=lambda _x, n=node: self._apply_preset(n, 5))
        cmds.button(label=self._tr("p_log3"), annotation=self._ann("p_log3"), command=lambda _x, n=node: self._apply_preset(n, 3))
        cmds.button(label=self._tr("p_linear"), annotation=self._ann("p_linear"), command=lambda _x, n=node: self._apply_preset(n, 10))
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_basic"), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "envelope", self._lbl("envelope"), self._ann("envelope"))
        _safe_attr_ctrl(node, "blendMode", self._lbl("blendMode"), self._ann("blendMode"))
        _safe_attr_ctrl(node, "tetMode", self._lbl("tetMode"), self._ann("tetMode"))
        _safe_slider(node, "iteration", self._lbl("iteration"), 1, 50, self._ann("iteration"), field_min=1, field_max=200)
        _safe_attr_ctrl(node, "areaWeighted", self._lbl("areaWeighted"), self._ann("areaWeighted"))
        _safe_attr_ctrl(node, "anchorMode", self._lbl("anchorMode"), self._ann("anchorMode"))
        _safe_attr_ctrl(node, "rotationConsistency", self._lbl("rotationConsistency"), self._ann("rotationConsistency"))
        _safe_slider(node, "initRotation", self._lbl("initRotation"), -720.0, 720.0, self._ann("initRotation"), field_min=-3600.0, field_max=3600.0)
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_corr"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "correspondenceMode", self._lbl("correspondenceMode"), self._ann("correspondenceMode"))
        _safe_attr_ctrl(node, "preAlignMode", self._lbl("preAlignMode"), self._ann("preAlignMode"))
        _safe_attr_ctrl(node, "keepTargetPose", self._lbl("keepTargetPose"), self._ann("keepTargetPose"))
        _safe_attr_ctrl(node, "liveSurfaceTracking", self._lbl("liveSurfaceTracking"), self._ann("liveSurfaceTracking"))
        _safe_slider(node, "correspondenceIterations", self._lbl("correspondenceIterations"), 1, 200, self._ann("correspondenceIterations"), field_min=1, field_max=500)
        _safe_slider(node, "correspondenceStiffness", self._lbl("correspondenceStiffness"), 0.01, 50.0, self._ann("correspondenceStiffness"), field_min=0.001, field_max=1000.0)
        _safe_slider(node, "normalThreshold", self._lbl("normalThreshold"), -1.0, 0.95, self._ann("normalThreshold"), field_min=-1.0, field_max=0.95)
        _safe_slider(node, "landmarkWeight", self._lbl("landmarkWeight"), 0.0, 1000.0, self._ann("landmarkWeight"), field_min=0.0, field_max=10000.0)
        cmds.button(
            label=self._tr("rebind"),
            height=24,
            backgroundColor=(0.28, 0.44, 0.52),
            annotation=self._ann("rebind"),
            command=lambda _x, n=node: self.rebindCorrespondence(n),
        )
        cmds.setParent("..")
        cmds.setParent("..")

        has_pad = bool(self._find_connected_wc_info(node))
        cmds.frameLayout(label="{0} ({1})".format(self._tr("sec_weights"), len(indices)), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)
        if indices:
            if has_pad:
                cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(240, 160))
                cmds.button(
                    label=self._tr("zero_weights"),
                    height=22,
                    annotation=self._ann("zero_weights"),
                    command=lambda _x, n=node: self.resetAllWeights(n),
                )
                cmds.button(
                    label=self._tr("center_pad"),
                    height=22,
                    backgroundColor=(0.22, 0.44, 0.40),
                    annotation=self._ann("center_pad"),
                    command=lambda _x, n=node: self.centerPad(n),
                )
                cmds.setParent("..")
            else:
                cmds.button(
                    label=self._tr("zero_weights"),
                    height=22,
                    annotation=self._ann("zero_weights"),
                    command=lambda _x, n=node: self.resetAllWeights(n),
                )
        for idx in indices:
            bw_plug = "{0}.blendWeight[{1}]".format(node, idx)
            bm_plug = "{0}.blendMesh[{1}]".format(node, idx)
            alias = cmds.aliasAttr(bw_plug, query=True)
            if not alias:
                conns = cmds.listConnections(bm_plug, source=True, destination=False) or []
                alias = conns[0] if conns else "mesh_{0}".format(idx)

            src_shape = _get_source_shape(node, idx)
            src_vcount = cmds.polyEvaluate(src_shape, vertex=True) if src_shape else 0
            lm_count = _count_landmarks(node, idx)
            if src_vcount > 0 and base_vcount > 0:
                if src_vcount == base_vcount:
                    badge = self._tr("badge_same").format(src_vcount)
                else:
                    badge = self._tr("badge_mapped").format(src_vcount, base_vcount)
                if lm_count > 0:
                    badge = "{0}  [{1}]".format(badge, self._tr("badge_lm").format(lm_count))
            else:
                badge = ""

            cmds.columnLayout(adjustableColumn=True, rowSpacing=1)
            cmds.rowLayout(numberOfColumns=4, adjustableColumn=1, columnWidth4=(280, 50, 48, 64))
            cmds.attrFieldSliderGrp(label=alias, minValue=-1.0, maxValue=2.0, attribute=bw_plug, columnWidth3=(130, 52, 92), annotation=self._ann("blend_weight"))
            cmds.button(label=self._tr("solo"), annotation=self._ann("solo"), command=lambda _x, n=node, j=idx: self.soloBlendTarget(n, j))
            cmds.button(label=self._tr("sel_one"), annotation=self._ann("sel_one"), command=lambda _x, n=node, j=idx: self.selectSourceMesh(n, j))
            cmds.button(label=self._tr("remove"), annotation=self._ann("remove"), command=lambda _x, n=node, j=idx: self.removeBlendMesh(n, j))
            cmds.setParent("..")

            if badge:
                cmds.text(label="    " + badge, align="left")

            cmds.rowLayout(numberOfColumns=5, columnWidth5=(86, 86, 86, 82, 102))
            cmds.button(label=self._tr("add_lm"), height=20, annotation=self._ann("add_lm"), command=lambda _x, n=node, j=idx: self.addLandmarkFromSelection(n, j))
            cmds.button(label=self._tr("suggest_lm"), height=20, annotation=self._ann("suggest_lm"), command=lambda _x, n=node, j=idx: self.suggestLandmarks(n, j))
            cmds.button(label=self._tr("apply_lm"), height=20, annotation=self._ann("apply_lm"), command=lambda _x, n=node, j=idx: self.applyLandmarkLocators(n, j))
            cmds.button(label=self._tr("clear_lm"), height=20, annotation=self._ann("clear_lm"), command=lambda _x, n=node, j=idx: self.clearLandmarks(n, j))
            cmds.button(label=self._tr("bake_reg"), height=20, annotation=self._ann("bake_reg"), command=lambda _x, n=node, j=idx: self.bakeRegisteredMesh(n, j))
            cmds.setParent("..")
            cmds.setParent("..")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_vis"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "visualiseEnergy", self._lbl("visualiseEnergy"), self._ann("visualiseEnergy"))
        _safe_slider(node, "visualisationMultiplier", self._lbl("visualisationMultiplier"), 0.001, 100.0, self._ann("visualisationMultiplier"))
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.setParent(self._childLayout)

    def selectTargetMesh(self, node):
        base_tr = _get_base_transform(node)
        if not base_tr:
            cmds.warning(self._tr("warn_no_target").format(node))
            return None
        cmds.selectMode(object=True)
        cmds.select(base_tr, replace=True)
        _notify(self._tr("msg_sel_target").format(base_tr.rsplit("|", 1)[-1]))
        return base_tr

    def selectSourceMesh(self, node, idx):
        src_tr = _get_source_transform(node, idx)
        if not src_tr:
            return None
        cmds.selectMode(object=True)
        cmds.select(src_tr, replace=True)
        return src_tr

    def _apply_preset(self, node, blend_mode):
        if not self._require_node(node):
            return False
        plug = node + ".blendMode"
        if not _set_if_free(plug, blend_mode):
            cmds.warning(self._tr("msg_preset_skipped").format("blendMode", node))
            return False
        return True

    def _find_connected_wc_info(self, node):
        """Return list of (bw_idx, wc_node, wc_out_idx, ctrl_loc) for pad-driven weights."""
        if not node or not cmds.objExists(node):
            return []
        if not cmds.pluginInfo("weightController", query=True, loaded=True):
            return []
        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        info = []
        for idx in indices:
            plug = "{0}.blendWeight[{1}]".format(node, idx)
            if not cmds.objExists(plug):
                continue
            srcs = cmds.listConnections(plug, source=True, destination=False, plugs=True) or []
            if not srcs:
                continue
            src_node, _, src_attr = srcs[0].partition(".")
            if cmds.objExists(src_node) and cmds.nodeType(src_node) == "weightController" and "outputs[" in src_attr:
                try:
                    k = int(src_attr.split("outputs[", 1)[1].rstrip("]"))
                except Exception:
                    continue
                loc_conns = cmds.listConnections(src_node + ".locator", source=True, destination=False) or []
                ctrl_loc = loc_conns[0] if loc_conns else None
                info.append((idx, src_node, k, ctrl_loc))
        return info

    def _get_wc_corner_pos(self, wc_node, corner_idx):
        v_plug = "{0}.v[{1}]".format(wc_node, corner_idx)
        if not cmds.objExists(v_plug):
            return None
        conns = cmds.listConnections(v_plug, source=True, destination=False) or []
        if conns and cmds.objExists(conns[0] + ".translate"):
            try:
                pos = cmds.getAttr(conns[0] + ".translate")[0]
                return (float(pos[0]), float(pos[1]), float(pos[2]))
            except Exception:
                pass
        try:
            pos = cmds.getAttr(v_plug)[0]
            return (float(pos[0]), float(pos[1]), float(pos[2]))
        except Exception:
            return None

    def _set_ctrl_translate(self, ctrl_loc, pos):
        if not ctrl_loc or not cmds.objExists(ctrl_loc) or pos is None:
            return False
        ok = False
        for axis, val in zip(("tx", "ty", "tz"), pos):
            if _set_if_free("{0}.{1}".format(ctrl_loc, axis), float(val)):
                ok = True
        return ok

    def centerPad(self, node):
        if not self._require_node(node):
            return False
        wc_info = self._find_connected_wc_info(node)
        if not wc_info:
            return False
        wc_node = wc_info[0][1]
        ctrl_loc = wc_info[0][3]
        if not ctrl_loc:
            return False
        v_indices = cmds.getAttr(wc_node + ".v", multiIndices=True) or []
        pts = [self._get_wc_corner_pos(wc_node, k) for k in v_indices]
        pts = [p for p in pts if p is not None]
        if not pts:
            return False
        centroid = (
            sum(p[0] for p in pts) / float(len(pts)),
            sum(p[1] for p in pts) / float(len(pts)),
            sum(p[2] for p in pts) / float(len(pts)),
        )
        cmds.undoInfo(openChunk=True)
        try:
            moved = self._set_ctrl_translate(ctrl_loc, centroid)
            if moved:
                _notify(self._tr("msg_pad_centered").format(ctrl_loc.rsplit("|", 1)[-1], node))
            return moved
        finally:
            cmds.undoInfo(closeChunk=True)

    def resetAllWeights(self, node):
        if not self._require_node(node):
            return
        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        wc_info = self._find_connected_wc_info(node)
        pad_indices = {item[0] for item in wc_info}
        cmds.undoInfo(openChunk=True)
        try:
            if wc_info:
                self.centerPad(node)
            skipped = 0
            changed = 0
            for idx in indices:
                if idx in pad_indices:
                    continue
                plug = "{0}.blendWeight[{1}]".format(node, idx)
                if not cmds.objExists(plug):
                    continue
                if _set_if_free(plug, 0.0):
                    changed += 1
                else:
                    skipped += 1
            if skipped > 0:
                cmds.warning(self._tr("warn_weights_locked").format(skipped, node))
            if changed > 0 or not wc_info:
                _notify(self._tr("msg_zeroed").format(node))
        finally:
            cmds.undoInfo(closeChunk=True)

    def soloBlendTarget(self, node, solo_idx):
        if not self._require_node(node):
            return
        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        wc_info = self._find_connected_wc_info(node)
        wc_by_idx = {item[0]: item for item in wc_info}
        cmds.undoInfo(openChunk=True)
        try:
            if solo_idx in wc_by_idx:
                _, wc_node, k, ctrl_loc = wc_by_idx[solo_idx]
                pos = self._get_wc_corner_pos(wc_node, k)
                if ctrl_loc and pos is not None and self._set_ctrl_translate(ctrl_loc, pos):
                    _notify(self._tr("msg_solo_pad").format(ctrl_loc.rsplit("|", 1)[-1], solo_idx, node))
            skipped = 0
            for idx in indices:
                if idx in wc_by_idx:
                    continue
                plug = "{0}.blendWeight[{1}]".format(node, idx)
                if not cmds.objExists(plug):
                    continue
                if not _set_if_free(plug, 1.0 if idx == solo_idx else 0.0):
                    skipped += 1
            if skipped > 0:
                cmds.warning(self._tr("warn_weights_locked").format(skipped, node))
            if solo_idx not in wc_by_idx:
                _notify(self._tr("msg_solo").format(node, solo_idx))
        finally:
            cmds.undoInfo(closeChunk=True)

    # ------------------------------------------------------------------
    # Core creation & blend mesh management
    # ------------------------------------------------------------------
    def initPlugin(self, deformerType="nwayBlender"):
        if not _ensure_plugin_loaded(deformerType):
            return None
        sources, target, state = self._resolve_create_selection()
        if state == "none":
            cmds.warning(self._tr("warn_sel_nway"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(target, replace=True)
            deformer = cmds.deformer(type=deformerType)[0]
            cmds.makePaintable(deformerType, "weights", attrType="multiFloat", shapeMode="deformer")
            if sources:
                self._attach_meshes(deformer, sources)
            _notify(self._tr("msg_created").format(deformerType, deformer))
            self.updateUI()
            return deformer
        finally:
            cmds.undoInfo(closeChunk=True)

    def _attach_meshes(self, deformer, src_transforms):
        existing = cmds.getAttr(deformer + ".blendMesh", multiIndices=True) or []
        next_idx = (max(existing) + 1) if existing else 0
        # Guard against DG cycles (attaching deformer's own base geometry) & duplicate sources
        base_shapes = set()
        for g in (cmds.deformer(deformer, query=True, geometry=True) or []):
            lg = (cmds.ls(g, long=True) or [g])[0]
            base_shapes.add(lg)
            sh = _get_mesh_shape(g)
            if sh:
                base_shapes.add((cmds.ls(sh, long=True) or [sh])[0])
            tr = _get_transform_from_node(g)
            if tr:
                for rel in (cmds.listRelatives(tr, shapes=True, type="mesh", fullPath=True) or []):
                    base_shapes.add(rel)
        connected_shapes = set()
        for ex_idx in existing:
            ex_sh = _get_source_shape(deformer, ex_idx)
            if ex_sh:
                connected_shapes.add((cmds.ls(ex_sh, long=True) or [ex_sh])[0])
        attached = 0
        for tr in src_transforms:
            shape = _get_mesh_shape(tr)
            if not shape:
                continue
            shape_l = (cmds.ls(shape, long=True) or [shape])[0]
            short = tr.rsplit("|", 1)[-1]
            if shape_l in base_shapes:
                cmds.warning(self._tr("warn_cycle_skip").format(short))
                continue
            if shape_l in connected_shapes:
                cmds.warning(self._tr("warn_dup_skip").format(short))
                continue
            idx = next_idx
            next_idx += 1
            cmds.setAttr("{0}.bw[{1}]".format(deformer, idx), 0.0)
            cmds.connectAttr(shape + ".outMesh", "{0}.blendMesh[{1}]".format(deformer, idx), force=True)
            connected_shapes.add(shape_l)
            safe_name = short.replace("|", "_").replace(":", "_")
            try:
                cmds.aliasAttr(safe_name, "{0}.bw[{1}]".format(deformer, idx))
            except Exception:
                pass
            attached += 1
        return attached

    def addBlendMeshes(self, node):
        if not self._require_node(node):
            return 0
        meshes = [t for t in (cmds.ls(selection=True, type="transform", long=True) or []) if _get_mesh_shape(t)]
        if not meshes:
            cmds.warning(self._tr("warn_sel_nway"))
            return 0
        cmds.undoInfo(openChunk=True)
        try:
            count = self._attach_meshes(node, meshes)
            self.updateUI()
            return count
        finally:
            cmds.undoInfo(closeChunk=True)

    def removeBlendMesh(self, node, idx):
        bm_plug = "{0}.blendMesh[{1}]".format(node, idx)
        cmds.undoInfo(openChunk=True)
        try:
            srcs = cmds.listConnections(bm_plug, plugs=True, source=True, destination=False) or []
            for s in srcs:
                cmds.disconnectAttr(s, bm_plug)
            for attr in ("blendMesh", "blendWeight", "landmarkData"):
                ap = "{0}.{1}[{2}]".format(node, attr, idx)
                if cmds.objExists(ap):
                    try:
                        cmds.removeMultiInstance(ap, b=True)
                    except Exception:
                        pass
            grp = _landmark_group_name(node, idx)
            if cmds.objExists(grp):
                cmds.delete(grp)
            self.updateUI()
        finally:
            cmds.undoInfo(closeChunk=True)

    # ------------------------------------------------------------------
    # Semi-auto correspondence & inspection tools
    # ------------------------------------------------------------------
    def _bump_rebind(self, node):
        plug = node + ".rebindCorrespondence"
        if cmds.objExists(plug):
            cmds.setAttr(plug, int(cmds.getAttr(plug)) + 1)

    def rebindCorrespondence(self, node):
        plug = node + ".rebindCorrespondence"
        if not cmds.objExists(plug):
            return
        self._bump_rebind(node)
        base_tr = _get_base_transform(node)
        try:
            cmds.dgeval(node + ".outputGeometry")
        except Exception:
            if base_tr:
                try:
                    cmds.dgeval(base_tr)
                except Exception:
                    pass
        _notify(self._tr("msg_rebound").format(node))
        self.updateUI()

    def addLandmarkFromSelection(self, node, idx=None):
        """Append baseVtx:targetVtx pair(s) from currently selected vertices."""
        sel_order_was_on = False
        try:
            sel_order_was_on = bool(cmds.selectPref(query=True, trackSelectionOrder=True))
        except Exception:
            sel_order_was_on = False
        sel = cmds.ls(orderedSelection=True, flatten=True) or cmds.ls(selection=True, flatten=True) or []
        vtx_sel = [s for s in sel if ".vtx[" in s]
        base_tr = _get_base_transform(node)
        base_shape = _get_mesh_shape(base_tr) if base_tr else None
        if not vtx_sel or not base_tr:
            cmds.warning(self._tr("warn_sel_lm"))
            return None

        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        src_map = {}
        for j in indices:
            st = _get_source_transform(node, j)
            ss = _get_source_shape(node, j)
            if st:
                src_map[j] = (st, ss)

        def _parse_vtx(item):
            obj, comp = item.split(".vtx[", 1)
            v_idx = int(comp.rstrip("]"))
            tr = _get_transform_from_node(obj)
            sh = _get_mesh_shape(obj)
            return tr, sh, v_idx

        base_vtx = []
        target_vtx_by_idx = {}
        def _long(n):
            if not n:
                return ""
            res = cmds.ls(n, long=True) or []
            return res[0] if res else n

        base_tr_l = _long(base_tr)
        base_shape_l = _long(base_shape)
        src_map_l = {j: (_long(st), _long(ss)) for j, (st, ss) in src_map.items()}
        for item in vtx_sel:
            tr, sh, v_idx = _parse_vtx(item)
            tr_l, sh_l = _long(tr), _long(sh)
            if (base_tr_l and tr_l == base_tr_l) or (base_shape_l and sh_l == base_shape_l):
                base_vtx.append(v_idx)
                continue
            for j, (st_l, ss_l) in src_map_l.items():
                if idx is not None and j != idx:
                    continue
                if (st_l and tr_l == st_l) or (ss_l and sh_l == ss_l):
                    target_vtx_by_idx.setdefault(j, []).append(v_idx)
                    break

        if idx is None and target_vtx_by_idx:
            idx = sorted(target_vtx_by_idx.keys())[0]

        tgt_vtx = target_vtx_by_idx.get(idx, []) if idx is not None else []
        n_pairs = min(len(base_vtx), len(tgt_vtx))
        if n_pairs == 0:
            cmds.warning(self._tr("warn_sel_lm"))
            return None
        if n_pairs > 1 and not sel_order_was_on:
            cmds.warning(self._tr("warn_sel_order_off"))
            n_pairs = 1

        plug = "{0}.landmarkData[{1}]".format(node, idx)
        existing = cmds.getAttr(plug) or ""
        tokens = [t for t in existing.replace(",", " ").replace(";", " ").split() if ":" in t]
        for k in range(n_pairs):
            tokens.append("{0}:{1}".format(base_vtx[k], tgt_vtx[k]))
        new_str = ",".join(tokens)

        cmds.undoInfo(openChunk=True)
        try:
            cmds.setAttr(plug, new_str, type="string")
            self._bump_rebind(node)
            _notify(self._tr("msg_lm_added").format(n_pairs, node, idx))
            self.updateUI()
            return new_str
        finally:
            cmds.undoInfo(closeChunk=True)

    def suggestLandmarks(self, node, idx, count=6):
        """Create editable color-coded locator pairs using farthest-point sampling."""
        base_tr = _get_base_transform(node)
        src_tr = _get_source_transform(node, idx)
        if not base_tr or not src_tr:
            cmds.warning(self._tr("warn_sel_nway"))
            return None

        base_pts = _get_base_rest_points(node)
        if not base_pts:
            return None
        chosen = _farthest_point_sample(base_pts, count)

        base_tr = _get_base_transform(node)
        try:
            cmds.dgeval(node + ".outputGeometry")
        except Exception:
            pass
        reg = None
        reg_plug = "{0}.registeredPoints[{1}]".format(node, idx)
        if cmds.objExists(reg_plug):
            try:
                reg = cmds.getAttr(reg_plug)
            except Exception:
                reg = None

        src_pts_ws = None
        if not reg or len(reg) != len(base_pts) * 3:
            src_shape = _get_source_shape(node, idx)
            fn_src = OpenMaya.MFnMesh(_get_dag_path(src_shape))
            mpts = OpenMaya.MPointArray()
            fn_src.getPoints(mpts, OpenMaya.MSpace.kWorld)
            src_pts_ws = [(mpts[i].x, mpts[i].y, mpts[i].z) for i in range(mpts.length())]

        grp_name = _landmark_group_name(node, idx)
        cmds.undoInfo(openChunk=True)
        try:
            if cmds.objExists(grp_name):
                cmds.delete(grp_name)
            grp = cmds.group(empty=True, name=grp_name)
            keep_pose = bool(cmds.getAttr(node + ".keepTargetPose")) if cmds.objExists(node + ".keepTargetPose") else False
            src_shape = _get_source_shape(node, idx)
            fn_src_obj = OpenMaya.MFnMesh(_get_dag_path(src_shape))
            m_src_pts = OpenMaya.MPointArray()
            fn_src_obj.getPoints(m_src_pts, OpenMaya.MSpace.kWorld)
            src_ws_center = (
                sum(m_src_pts[i].x for i in range(m_src_pts.length())) / float(max(1, m_src_pts.length())),
                sum(m_src_pts[i].y for i in range(m_src_pts.length())) / float(max(1, m_src_pts.length())),
                sum(m_src_pts[i].z for i in range(m_src_pts.length())) / float(max(1, m_src_pts.length())),
            )
            base_c = (
                sum(p[0] for p in base_pts) / float(len(base_pts)),
                sum(p[1] for p in base_pts) / float(len(base_pts)),
                sum(p[2] for p in base_pts) / float(len(base_pts)),
            )
            base_c_ws = _local_to_world_point(base_c, base_tr)

            for r, bv in enumerate(chosen):
                bp_local = base_pts[bv]
                bp_ws = _local_to_world_point(bp_local, base_tr)
                lb = cmds.spaceLocator(name="{0}_idx{1}_lm_base_{2}".format(node, idx, r))[0]
                cmds.xform(lb, worldSpace=True, translation=bp_ws)
                cmds.addAttr(lb, longName="baseVtx", attributeType="long", defaultValue=bv, keyable=False)
                cmds.setAttr(lb + ".baseVtx", bv)
                _set_locator_color(lb, 6)  # blue
                cmds.parent(lb, grp)

                if reg and len(reg) == len(base_pts) * 3:
                    rp_local = (reg[3 * bv], reg[3 * bv + 1], reg[3 * bv + 2])
                    if keep_pose:
                        tp_ws = _local_to_world_point(rp_local, src_tr)
                    else:
                        rp_ws = _local_to_world_point(rp_local, base_tr)
                        tp_ws = (
                            rp_ws[0] - base_c_ws[0] + src_ws_center[0],
                            rp_ws[1] - base_c_ws[1] + src_ws_center[1],
                            rp_ws[2] - base_c_ws[2] + src_ws_center[2],
                        )
                elif src_pts_ws:
                    guess = (
                        bp_ws[0] - base_c_ws[0] + src_ws_center[0],
                        bp_ws[1] - base_c_ws[1] + src_ws_center[1],
                        bp_ws[2] - base_c_ws[2] + src_ws_center[2],
                    )
                    tp_ws = min(src_pts_ws, key=lambda q: _dist2(q, guess))
                else:
                    tp_ws = bp_ws

                lt = cmds.spaceLocator(name="{0}_idx{1}_lm_target_{2}".format(node, idx, r))[0]
                cmds.xform(lt, worldSpace=True, translation=tp_ws)
                _set_locator_color(lt, 13)  # red
                cmds.parent(lt, grp)
                try:
                    cmds.geometryConstraint(src_tr, lt)
                except Exception:
                    pass

            _notify(self._tr("msg_lm_suggested").format(len(chosen), grp))
            return grp
        finally:
            cmds.undoInfo(closeChunk=True)

    def applyLandmarkLocators(self, node, idx):
        """Convert editable landmark locator pairs into baseVtx:TtriIdx:u:v tokens."""
        grp = _landmark_group_name(node, idx)
        if not cmds.objExists(grp):
            cmds.warning(self._tr("warn_no_lm_grp").format(idx))
            return None

        base_tr = _get_base_transform(node)
        src_tr = _get_source_transform(node, idx)
        src_shape = _get_source_shape(node, idx)
        if not base_tr or not src_tr or not src_shape:
            return None

        base_pts = _get_base_rest_points(node)
        if not base_pts:
            return None

        # Read source triangles in object space (matches MFnMesh::getTriangles in C++)
        fn_src = OpenMaya.MFnMesh(_get_dag_path(src_shape))
        m_src_pts = OpenMaya.MPointArray()
        fn_src.getPoints(m_src_pts, OpenMaya.MSpace.kObject)
        src_pts = [(m_src_pts[i].x, m_src_pts[i].y, m_src_pts[i].z) for i in range(m_src_pts.length())]
        tri_counts = OpenMaya.MIntArray()
        tri_indices = OpenMaya.MIntArray()
        fn_src.getTriangles(tri_counts, tri_indices)
        n_tris = tri_indices.length() // 3

        children = cmds.listRelatives(grp, children=True, type="transform", fullPath=True) or []
        base_locs = {}
        tgt_locs = {}
        for ch in children:
            short = ch.rsplit("|", 1)[-1]
            if "_lm_base_" in short:
                key = short.rsplit("_lm_base_", 1)[-1]
                base_locs[key] = ch
            elif "_lm_target_" in short:
                key = short.rsplit("_lm_target_", 1)[-1]
                tgt_locs[key] = ch
            elif short.startswith("lm_base_"):
                key = short[len("lm_base_"):]
                base_locs[key] = ch
            elif short.startswith("lm_target_"):
                key = short[len("lm_target_"):]
                tgt_locs[key] = ch

        tokens = []
        for key in sorted(base_locs.keys()):
            if key not in tgt_locs:
                continue
            lb = base_locs[key]
            lt = tgt_locs[key]
            if cmds.objExists(lb + ".baseVtx"):
                bv = int(cmds.getAttr(lb + ".baseVtx"))
            else:
                bp_ws = cmds.xform(lb, query=True, worldSpace=True, translation=True)
                bp_ls = _world_to_local_point(bp_ws, base_tr)
                bv = min(range(len(base_pts)), key=lambda i: _dist2(base_pts[i], bp_ls))

            tp_ws = cmds.xform(lt, query=True, worldSpace=True, translation=True)
            tp_ls = _world_to_local_point(tp_ws, src_tr)

            best_tri = 0
            best_bary = (1.0, 0.0, 0.0)
            best_d2 = 1e300
            for t in range(n_tris):
                a = src_pts[tri_indices[3 * t]]
                b = src_pts[tri_indices[3 * t + 1]]
                c = src_pts[tri_indices[3 * t + 2]]
                q, bary = _closest_point_on_triangle(tp_ls, a, b, c)
                d2 = _dist2(tp_ls, q)
                if d2 < best_d2:
                    best_d2 = d2
                    best_tri = t
                    best_bary = bary
            tokens.append("{0}:T{1}:{2:.6f}:{3:.6f}".format(bv, best_tri, best_bary[1], best_bary[2]))

        new_str = ",".join(tokens)
        plug = "{0}.landmarkData[{1}]".format(node, idx)
        cmds.undoInfo(openChunk=True)
        try:
            cmds.setAttr(plug, new_str, type="string")
            self._bump_rebind(node)
            _notify(self._tr("msg_lm_applied").format(len(tokens), node, idx))
            self.updateUI()
            return new_str
        finally:
            cmds.undoInfo(closeChunk=True)

    def clearLandmarks(self, node, idx):
        plug = "{0}.landmarkData[{1}]".format(node, idx)
        grp = _landmark_group_name(node, idx)
        cmds.undoInfo(openChunk=True)
        try:
            if cmds.objExists(plug):
                cmds.setAttr(plug, "", type="string")
            if cmds.objExists(grp):
                cmds.delete(grp)
            if cmds.objExists(node + ".rebindCorrespondence"):
                self._bump_rebind(node)
            _notify(self._tr("msg_lm_cleared").format(node, idx))
            self.updateUI()
        finally:
            cmds.undoInfo(closeChunk=True)

    def bakeRegisteredMesh(self, node, idx):
        """Bake registeredPoints[idx] onto a copy of the base mesh for inspection/sculpting."""
        base_tr = _get_base_transform(node)
        try:
            cmds.dgeval(node + ".outputGeometry")
        except Exception:
            if base_tr:
                try:
                    cmds.dgeval(base_tr)
                except Exception:
                    pass
        reg_plug = "{0}.registeredPoints[{1}]".format(node, idx)
        reg = None
        if cmds.objExists(reg_plug):
            try:
                reg = cmds.getAttr(reg_plug)
            except Exception:
                reg = None
        if not reg:
            cmds.warning(self._tr("warn_no_reg").format(idx))
            return None

        src_tr = _get_source_transform(node, idx) or "blend"
        if not base_tr or not cmds.objExists(base_tr):
            return None

        cmds.undoInfo(openChunk=True)
        try:
            new_name = "{0}_registered_{1}".format(src_tr.replace("|", "_").replace(":", "_"), idx)
            prev_env = cmds.getAttr(node + ".envelope") if cmds.objExists(node + ".envelope") else 1.0
            changed_env = _set_if_free(node + ".envelope", 0.0)
            try:
                new_tr = cmds.duplicate(base_tr, name=new_name)[0]
            finally:
                if changed_env:
                    _set_if_free(node + ".envelope", prev_env)
            # Remove any copied intermediate shapes so new_tr is a clean standalone mesh
            shapes = cmds.listRelatives(new_tr, shapes=True, fullPath=True) or []
            for sh in shapes:
                try:
                    if cmds.getAttr(sh + ".intermediateObject"):
                        cmds.delete(sh)
                except Exception:
                    pass
            # Unlock transform channels and reset local SRT to identity
            for attr in ("tx", "ty", "tz", "rx", "ry", "rz", "sx", "sy", "sz"):
                ap = "{0}.{1}".format(new_tr, attr)
                if cmds.objExists(ap) and cmds.getAttr(ap, lock=True):
                    cmds.setAttr(ap, lock=False)
            cmds.xform(new_tr, objectSpace=True, translation=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0))
            n_verts = len(reg) // 3
            for i in range(n_verts):
                cmds.xform(
                    "{0}.vtx[{1}]".format(new_tr, i),
                    objectSpace=True,
                    translation=(reg[3 * i], reg[3 * i + 1], reg[3 * i + 2]),
                )
            _notify(self._tr("msg_baked").format(new_tr))
            return new_tr
        finally:
            cmds.undoInfo(closeChunk=True)

    # ------------------------------------------------------------------
    # WeightController helpers
    # ------------------------------------------------------------------
    def createWeightController(self):
        if not _ensure_plugin_loaded("weightController"):
            return None
        objs = cmds.ls(selection=True, type="transform") or []
        if len(objs) < 2:
            cmds.warning(self._tr("warn_sel_wc"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            node = cmds.createNode("weightController")
            cmds.connectAttr(objs[-1] + ".translate", node + ".lc", force=True)
            for i, obj in enumerate(objs[:-1]):
                cmds.connectAttr(obj + ".translate", "{0}.v[{1}]".format(node, i), force=True)
            _notify(self._tr("msg_created").format("weightController", node))
            self.updateUI()
            return node
        finally:
            cmds.undoInfo(closeChunk=True)

    def _cleanup_exclusive_wcs(self, nway_node):
        """Delete weightController nodes exclusively driving nway_node."""
        if not cmds.pluginInfo("weightController", query=True, loaded=True):
            return 0
        deleted = 0
        for wc in list(cmds.ls(type="weightController") or []):
            dsts = cmds.listConnections(wc + ".outputs", source=False, destination=True) or []
            if not dsts:
                continue
            dst_set = set(dsts)
            if dst_set == {nway_node}:
                try:
                    cmds.delete(wc)
                    deleted += 1
                except Exception:
                    pass
        return deleted

    def buildAutoWeightController(self, nway_node):
        if not _ensure_plugin_loaded("weightController"):
            return None
        if not nway_node or not cmds.objExists(nway_node):
            return None
        indices = cmds.getAttr(nway_node + ".blendMesh", multiIndices=True) or []
        if len(indices) < 2:
            cmds.warning(self._tr("warn_pad_min").format(nway_node))
            return None
        base_tr = _get_base_transform(nway_node)
        if base_tr and cmds.objExists(base_tr):
            bb = cmds.exactWorldBoundingBox(base_tr)
            width = max(bb[3] - bb[0], 2.0)
            height = max(bb[4] - bb[1], 2.0)
            cx = bb[3] + width * 0.9
            cy = 0.5 * (bb[1] + bb[4])
            cz = 0.5 * (bb[2] + bb[5])
            radius = max(0.35 * max(width, height), 1.0)
        else:
            cx, cy, cz, radius = 4.0, 0.0, 0.0, 1.5

        n_pts = len(indices)
        pad_name = "{0}_weightPad_grp".format(nway_node)
        cmds.undoInfo(openChunk=True)
        try:
            self._cleanup_exclusive_wcs(nway_node)
            if cmds.objExists(pad_name):
                cmds.delete(pad_name)
            pad_grp = cmds.group(empty=True, name=pad_name)
            corner_pts = []
            corners = []
            for k in range(n_pts):
                if n_pts == 2:
                    px = cx + (-radius if k == 0 else radius)
                    py = cy
                else:
                    ang = 0.5 * math.pi - (2.0 * math.pi * k) / float(n_pts)
                    px = cx + radius * math.cos(ang)
                    py = cy + radius * math.sin(ang)
                pz = cz
                corner_pts.append((px, py, pz))
                loc = cmds.spaceLocator(name="{0}_pad_handle_{1}".format(nway_node, k))[0]
                cmds.xform(loc, worldSpace=True, translation=(px, py, pz))
                _set_locator_color(loc, 17)
                cmds.parent(loc, pad_grp)
                corners.append(loc)

            outline_pts = list(corner_pts)
            if n_pts >= 3:
                outline_pts.append(corner_pts[0])
            outline = cmds.curve(degree=1, point=outline_pts, name="{0}_pad_outline".format(nway_node))
            for sh in (cmds.listRelatives(outline, shapes=True, fullPath=True) or []):
                try:
                    cmds.setAttr(sh + ".overrideEnabled", True)
                    cmds.setAttr(sh + ".overrideDisplayType", 1)
                except Exception:
                    pass
            cmds.parent(outline, pad_grp)

            ctrl_loc = cmds.spaceLocator(name="{0}_Weight_Controller".format(nway_node))[0]
            cmds.xform(ctrl_loc, worldSpace=True, translation=(cx, cy, cz))
            _set_locator_color(ctrl_loc, 14)
            cmds.parent(ctrl_loc, pad_grp)

            wc_node = cmds.createNode("weightController", name="{0}_weightController".format(nway_node))
            cmds.connectAttr(ctrl_loc + ".translate", wc_node + ".lc", force=True)
            for k, (loc, idx) in enumerate(zip(corners, indices)):
                cmds.connectAttr(loc + ".translate", "{0}.v[{1}]".format(wc_node, k), force=True)
                cmds.connectAttr(
                    "{0}.outputs[{1}]".format(wc_node, k),
                    "{0}.blendWeight[{1}]".format(nway_node, idx),
                    force=True,
                )

            cmds.selectMode(object=True)
            cmds.select(ctrl_loc, replace=True)
            if not cmds.about(batch=True):
                try:
                    cmds.setToolTo("Move")
                except Exception:
                    pass
            _notify(self._tr("msg_pad_created").format(wc_node, nway_node))
            self.updateUI()
            return (wc_node, ctrl_loc, pad_grp)
        finally:
            cmds.undoInfo(closeChunk=True)

    def _connect_wc(self, wc):
        om = self._wc_menus.get(wc)
        if not om or not cmds.optionMenu(om, exists=True):
            return
        target = cmds.optionMenu(om, query=True, value=True)
        if not target or target == "(none)" or not cmds.objExists(target):
            return
        indices = cmds.getAttr(target + ".blendMesh", multiIndices=True) or []
        v_indices = cmds.getAttr(wc + ".v", multiIndices=True) or []
        n_wc = len(v_indices)
        n_nw = len(indices)
        n_conn = min(n_wc, n_nw) if n_wc > 0 else n_nw
        cmds.undoInfo(openChunk=True)
        try:
            for k in range(n_conn):
                idx = indices[k]
                cmds.connectAttr(
                    "{0}.outputs[{1}]".format(wc, k),
                    "{0}.blendWeight[{1}]".format(target, idx),
                    force=True,
                )
            if n_wc > 0 and n_wc != n_nw:
                cmds.warning(self._tr("warn_wc_count_mismatch").format(wc, n_wc, target, n_nw, n_conn))
            _notify(self._tr("msg_connected").format(wc, target))
        finally:
            cmds.undoInfo(closeChunk=True)

    def disconnectWeightController(self, wc, target=None):
        if target is None:
            om = self._wc_menus.get(wc)
            if om and cmds.optionMenu(om, exists=True):
                val = cmds.optionMenu(om, query=True, value=True)
                if val and val != "(none)" and cmds.objExists(val):
                    target = val
        if not wc or not cmds.objExists(wc):
            return 0
        count = 0
        cmds.undoInfo(openChunk=True)
        try:
            conns = cmds.listConnections(wc + ".outputs", source=False, destination=True, plugs=True, connections=True) or []
            for i in range(0, len(conns), 2):
                src_p = conns[i]
                dst_p = conns[i + 1]
                if target and not dst_p.startswith(target + "."):
                    continue
                try:
                    cmds.disconnectAttr(src_p, dst_p)
                    count += 1
                except Exception:
                    pass
            _notify(self._tr("msg_disconnected").format(wc, target or "*"))
        finally:
            cmds.undoInfo(closeChunk=True)
        return count

    def deleteNode(self, node):
        if cmds.objExists(node):
            cmds.undoInfo(openChunk=True)
            try:
                is_nway = (cmds.nodeType(node) == "nwayBlender")
                if is_nway:
                    self._cleanup_exclusive_wcs(node)
                    pad_name = "{0}_weightPad_grp".format(node)
                    if cmds.objExists(pad_name):
                        cmds.delete(pad_name)
                    lm_grps = cmds.ls("{0}_landmarks_idx*_grp".format(node), type="transform") or []
                    if lm_grps:
                        cmds.delete(lm_grps)
                cmds.delete(node)
            finally:
                cmds.undoInfo(closeChunk=True)
        self.updateUI()

    def updateUI(self):
        if cmds.about(batch=True) or not self._childLayout:
            return
        if getattr(self, "_refresh_pending", False):
            return
        self._refresh_pending = True
        cmds.evalDeferred(self._do_update_ui, lowestPriority=True)

    def _do_update_ui(self):
        self._refresh_pending = False
        if cmds.about(batch=True) or not self._childLayout:
            return
        if cmds.columnLayout(self._childLayout, exists=True):
            cmds.deleteUI(self._childLayout)
        self.createUISet()


def show():
    return UI_NwayBlender()
