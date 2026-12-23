# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for WeightController plugin (Maya 2014 - 2027).

Legacy usage:
    import ui_weightController
    ui_weightController.UI_WeightController()
"""

import math
import os
import maya.cmds as cmds

OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "Weight Controller",
        "how_title": "How to Use",
        "how_body": (
            "1. Place vertex handle transforms at polygon corners + a controller transform.\n"
            "2. Select the handle transforms first, Shift-select the controller last, and click Create.\n"
            "3. Choose a target nwayBlender node and click 'Connect'.\n"
            "4. Click 'Move Handle' and drag the controller in the polygon plane to blend."
        ),
        "create": "Create WeightController",
        "build_pad": "Build 2D Controller Pad",
        "open_sample_btn": "Open Sample Scene",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "select": "Select",
        "delete": "Delete",
        "connect": "Connect",
        "disconnect": "Unlink",
        "move_handle": "Move Handle",
        "menu_plugin": "Plugin",
        "menu_create": "Create",
        "menu_samples": "Samples",
        "menu_help": "Help",
        "menu_help_guide": "Usage Guide...",
        "help_win_title": "Weight Controller - Usage Guide",
        "close": "Close",
        "help_detail": (
            "Weight Controller - Usage Guide\n"
            "===============================\n\n"
            "1. Creating a Weight Controller\n"
            "  - Place one handle transform (e.g. locator) at each corner of a 2D polygon\n"
            "    (one corner per blend shape mesh).\n"
            "  - Create a controller transform (e.g. locator) inside that polygon.\n"
            "  - Select all corner handle transforms first, then Shift-select the controller\n"
            "    transform last.\n"
            "  - Click 'Create WeightController'.\n\n"
            "2. Connecting to nwayBlender\n"
            "  - Select the target nwayBlender node from the 'Target' dropdown.\n"
            "  - Click 'Connect' to link outputs[i] -> blendWeight[i].\n\n"
            "3. Interactive Blending\n"
            "  - Click 'Move Handle' on the card to select the controller transform with\n"
            "    the Move tool active.\n"
            "  - Drag the controller inside (or outside) the polygon plane to compute\n"
            "    smooth mean value coordinate weights (sums to 1.0).\n"
            "  - Moving outside the polygon extrapolates beyond [0, 1]."
        ),
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
        "empty": "No weightController nodes in the current scene.",
        "sel_none": "Selection: none (select corner handles -> Shift-select controller handle last)",
        "sel_one": "Selection: {0} (Shift-select controller handle last)",
        "sel_ready": "Ready: Corner Handles ({0})  ->  Controller = {1}",
        "warn_sel": "Select vertex handle transforms first, then Shift-select the controller transform last.",
        "warn_nway": "No nwayBlender node found in the scene.",
        "warn_pad_min": "{0} needs at least 2 connected blend meshes to build a 2D controller pad.",
        "warn_missing": "Plugin 'weightController' could not be loaded for Maya {0}. Build it with 'python build.py'.",
        "msg_conn": "Connected {0} -> {1}",
        "msg_disconn": "Disconnected {0} from {1}",
        "msg_pad_created": "Built 2D controller pad '{0}' connected to '{1}'.",
        "menu_unkey_sample": "Release Sample Keys",
        "msg_keys_released": "Released animation keys on {0} item(s) and moved to frame {1}.",
        "warn_wc_count_mismatch": "Corner count mismatch: '{0}' has {1} corner(s), '{2}' has {3} blend mesh(es). Connected {4} pair(s).",
    },
    "ja": {
        "title": "Weight Controller",
        "how_title": "使い方",
        "how_body": (
            "1. 多角形の各頂点にハンドル用トランスフォームと、操作用コントローラを配置します。\n"
            "2. 頂点ハンドル → 最後にコントローラの順に選択して「作成」を押します。\n"
            "3. 接続先の nwayBlender を選んで「接続」をクリックします。\n"
            "4. 「操作ハンドル」を押し、コントローラを平面内でドラッグしてブレンドします。"
        ),
        "create": "WeightController を作成",
        "build_pad": "2Dコントローラ自動作成",
        "open_sample_btn": "サンプルシーンを開く",
        "refresh": "更新",
        "lang_btn": "EN",
        "select": "選択",
        "delete": "削除",
        "connect": "接続",
        "disconnect": "切断",
        "move_handle": "操作ハンドル",
        "menu_plugin": "Plugin",
        "menu_create": "作成",
        "menu_samples": "サンプル",
        "menu_help": "ヘルプ",
        "menu_help_guide": "使い方ガイド...",
        "help_win_title": "Weight Controller - 使い方ガイド",
        "close": "閉じる",
        "help_detail": (
            "Weight Controller - 使い方ガイド\n"
            "================================\n\n"
            "1. Weight Controller の作成\n"
            "  - ブレンド形状の数だけハンドル用トランスフォーム（ロケーター等）を\n"
            "    2D 多角形の各角に配置します。\n"
            "  - 多角形の内側に操作用コントローラ（ロケーター等）を 1 つ作成します。\n"
            "  - 頂点ハンドル群を選択し、最後にコントローラを Shift+選択します。\n"
            "  - 「WeightController を作成」をクリックします。\n\n"
            "2. nwayBlender への接続\n"
            "  - 「Target」ドロップダウンから接続先の nwayBlender ノードを選びます。\n"
            "  - 「接続」を押すと outputs[i] -> blendWeight[i] が接続されます。\n\n"
            "3. 対話的なブレンド操作\n"
            "  - 「操作ハンドル」を押すとコントローラを選択して移動ツールに切り替えます。\n"
            "  - 多角形の平面内でコントローラをドラッグすると、平均値座標によって\n"
            "    合計 1.0 となる滑らかなブレンドウェイトが計算されます。\n"
            "  - 多角形の外へ移動すると外挿ウェイトになります。"
        ),
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
        "empty": "シーン内に weightController ノードがありません。",
        "sel_none": "選択中: なし（頂点ハンドル群 → 最後に操作コントローラを選択）",
        "sel_one": "選択中: {0}（最後に操作コントローラを Shift+選択）",
        "sel_ready": "準備完了: 頂点ハンドル ({0}個)  →  コントローラ = {1}",
        "warn_sel": "頂点ハンドルを選択し、最後にコントローラを Shift+選択してください。",
        "warn_nway": "シーン内に nwayBlender ノードがありません。",
        "warn_pad_min": "2D コントローラパッドの作成には {0} に 2 個以上のブレンドメッシュが必要です。",
        "warn_missing": "プラグイン 'weightController' を Maya {0} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_conn": "{0} を {1} に接続しました",
        "msg_disconn": "{0} と {1} の接続を解除しました",
        "msg_pad_created": "2D コントローラパッド '{0}' を作成し '{1}' に接続しました。",
        "menu_unkey_sample": "サンプルのキー解除",
        "msg_keys_released": "{0} 件のアニメーションキーを解除しフレーム {1} へ移動しました。",
        "warn_wc_count_mismatch": "頂点数が一致しません: '{0}' は {1} 角、'{2}' は {3} 個のブレンドメッシュがあります（{4} 組を接続しました）。",
    },
}

_ANN = {
    "en": {
        "refresh": "Reload the list of weightController nodes in the current scene.",
        "lang_btn": "Switch UI language between English and Japanese.",
        "help_btn": "Open the detailed usage guide.",
        "create": "Create a weightController node (select corner handles first, then controller last).",
        "build_pad": "Automatically build a 2D polygon controller pad for the scene's nwayBlender node.",
        "open_sample_btn": "Open the bundled interactive sample scene.",
        "target_menu": "Select the target nwayBlender node to receive weights.",
        "connect": "Connect this controller's outputs to the target nwayBlender's blendWeight attributes.",
        "disconnect": "Disconnect this controller from the target nwayBlender to edit sliders manually.",
        "move_handle": "Select the connected controller transform with the Move tool active.",
        "select": "Select this weightController node in Maya.",
        "delete": "Delete this weightController node from the scene.",
    },
    "ja": {
        "refresh": "シーン内の weightController ノード一覧を更新します。",
        "lang_btn": "UI 表示言語を英語 / 日本語で切り替えます。",
        "help_btn": "詳しい使い方ガイドを開きます。",
        "create": "weightController ノードを作成します（頂点ハンドル群 → 操作コントローラの順に選択）。",
        "build_pad": "シーン内の nwayBlender 用に 2D 多角形コントローラパッドを自動生成して接続します。",
        "open_sample_btn": "同梱のインタラクティブサンプルシーンを開きます。",
        "target_menu": "ウェイトを接続する先の nwayBlender ノードを選択します。",
        "connect": "このコントローラの出力をターゲットの blendWeight に接続します。",
        "disconnect": "ターゲットとの接続を解除して手動スライダー操作に戻します。",
        "move_handle": "接続された操作コントローラを選択し、移動ツールに切り替えます。",
        "select": "この weightController ノードを選択します。",
        "delete": "この weightController ノードをシーンから削除します。",
    },
}

_LBL = {
    "en": {
        "target": "Target",
    },
    "ja": {
        "target": "接続先",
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


def _ensure_plugin_loaded(plugin_name="weightController", quiet=False):
    try:
        if cmds.pluginInfo(plugin_name, query=True, loaded=True):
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
        for ext in (".mll", ".bundle", ".so"):
            fp = os.path.join(d, str(plugin_name + ext))
            if os.path.isfile(fp):
                try:
                    cmds.loadPlugin(fp, quiet=True)
                    return True
                except Exception:
                    pass
    if not quiet:
        cmds.warning(_TEXT[_get_lang()]["warn_missing"].format(_maya_version()))
    return False


class UI_WeightController(object):
    uiID = "WeightController"
    title = "WeightControllerCreator"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        self._how_collapsed = False
        self._sel_status_ctrl = None
        self._refresh_pending = False
        self._lang_pending = False
        _ensure_plugin_loaded("weightController", quiet=True)
        self._target_menus = {}
        if not cmds.about(batch=True):
            self._build_window()

    def _require_node(self, node):
        if node and cmds.objExists(node):
            return True
        self.updateUI()
        return False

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
        win = cmds.window(help_id, title=self._tr("help_win_title"), widthHeight=(520, 420), sizeable=True)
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
        win = cmds.window(self.uiID, title=self._tr("title"), menuBar=True, widthHeight=(440, 400), sizeable=True)
        cmds.menu(label=self._tr("menu_plugin"), tearOff=True)
        cmds.menuItem(label=self._tr("menu_create"), annotation=self._ann("create"), command=lambda _x: self.initPlugin())
        self._build_samples_menu()
        cmds.menu(label=self._tr("menu_help"), helpMenu=True, tearOff=True)
        cmds.menuItem(label=self._tr("menu_help_guide"), annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)
        cmds.rowLayout(numberOfColumns=4, adjustableColumn=1, columnAttach=[(1, "both", 2), (2, "both", 2), (3, "both", 2), (4, "both", 2)])
        cmds.text(label="<b>Weight Controller</b>", align="left")
        cmds.button(label=self._tr("refresh"), width=68, annotation=self._ann("refresh"), command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=60, annotation=self._ann("lang_btn"), command=lambda _x: self._toggle_lang())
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

        cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(215, 200))
        cmds.button(
            label=self._tr("create"),
            height=28,
            backgroundColor=(0.28, 0.48, 0.40),
            annotation=self._ann("create"),
            command=lambda _x: self.initPlugin(),
        )
        cmds.button(
            label=self._tr("build_pad"),
            height=28,
            backgroundColor=(0.22, 0.48, 0.42),
            annotation=self._ann("build_pad"),
            command=lambda _x: self.buildAutoWeightController(),
        )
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
                ("SelectionChanged", lambda: self.updateSelectionStatus()),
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

    def _on_scene_changed(self):
        self.updateSelectionStatus()
        self.updateUI()

    def updateSelectionStatus(self):
        objs = cmds.ls(selection=True, type="transform", long=False) or []
        if not objs:
            msg = self._tr("sel_none")
        elif len(objs) == 1:
            msg = self._tr("sel_one").format(objs[0].rsplit("|", 1)[-1])
        else:
            msg = self._tr("sel_ready").format(len(objs) - 1, objs[-1].rsplit("|", 1)[-1])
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
        if not targets:
            return 0
        t0 = cmds.playbackOptions(query=True, minTime=True)
        cmds.undoInfo(openChunk=True)
        try:
            cmds.currentTime(t0)
            cmds.cutKey(targets, clear=True)
            cmds.select(targets[0], replace=True)
        finally:
            cmds.undoInfo(closeChunk=True)
        print(self._tr("msg_keys_released").format(len(targets), t0))
        return len(targets)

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
        _ensure_plugin_loaded("weightController", quiet=True)
        _ensure_plugin_loaded("nwayBlender", quiet=True)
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
        if cmds.pluginInfo("weightController", query=True, loaded=True):
            wcs = cmds.ls(type="weightController") or []
            if wcs:
                self.selectControllerHandle(wcs[0])
        if cmds.window(self.uiID, exists=True):
            self.updateUI()
        return sample_path

    def createUISet(self):
        self._target_menus = {}
        cmds.setParent(self._parentLayout)
        self._childLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)
        wcs = (cmds.ls(type="weightController") or []) if cmds.pluginInfo("weightController", query=True, loaded=True) else []
        nways = (cmds.ls(type="nwayBlender") or []) if cmds.pluginInfo("nwayBlender", query=True, loaded=True) else []
        if not wcs:
            cmds.text(label=self._tr("empty"), align="center", height=32)
            if self._has_samples():
                cmds.button(label=self._tr("open_sample_btn"), height=26, annotation=self._ann("open_sample_btn"), command=lambda _x: self.loadSampleScene())
            return
        for wc in wcs:
            cmds.frameLayout(label=wc, collapsable=True, marginWidth=4, marginHeight=4)
            cmds.columnLayout(adjustableColumn=True, rowSpacing=3)
            cmds.rowLayout(numberOfColumns=3, adjustableColumn=1, columnWidth3=(250, 68, 68))
            om = cmds.optionMenu(label=self._lbl("target"), annotation=self._ann("target_menu"))
            if nways:
                for nw in nways:
                    cmds.menuItem(label=nw)
            else:
                cmds.menuItem(label="(none)")
            self._target_menus[wc] = om
            cmds.button(label=self._tr("connect"), annotation=self._ann("connect"), command=lambda _x, w=wc: self.connectOut(w))
            cmds.button(label=self._tr("disconnect"), annotation=self._ann("disconnect"), command=lambda _x, w=wc: self.disconnectWeightController(w))
            cmds.setParent("..")
            cmds.rowLayout(numberOfColumns=3, columnWidth3=(135, 120, 125))
            cmds.button(label=self._tr("move_handle"), backgroundColor=(0.22, 0.48, 0.42), annotation=self._ann("move_handle"), command=lambda _x, w=wc: self.selectControllerHandle(w))
            cmds.button(label=self._tr("select"), annotation=self._ann("select"), command=lambda _x, w=wc: cmds.select(w, replace=True))
            cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), annotation=self._ann("delete"), command=lambda _x, w=wc: self.deleteNode(w))
            cmds.setParent("..")
            cmds.setParent("..")
            cmds.setParent("..")

    def _cleanup_exclusive_wcs(self, nway_node):
        if not cmds.pluginInfo("weightController", query=True, loaded=True):
            return 0
        deleted = 0
        for wc in list(cmds.ls(type="weightController") or []):
            dsts = cmds.listConnections(wc + ".outputs", source=False, destination=True) or []
            if dsts and set(dsts) == {nway_node}:
                try:
                    cmds.delete(wc)
                    deleted += 1
                except Exception:
                    pass
        return deleted

    def buildAutoWeightController(self, nway_node=None):
        if not _ensure_plugin_loaded("weightController"):
            return None
        if nway_node is None:
            if cmds.pluginInfo("nwayBlender", query=True, loaded=True):
                nways = cmds.ls(type="nwayBlender") or []
                if nways:
                    nway_node = nways[0]
        if not nway_node or not cmds.objExists(nway_node):
            cmds.warning(self._tr("warn_nway"))
            return None
        indices = cmds.getAttr(nway_node + ".blendMesh", multiIndices=True) or []
        if len(indices) < 2:
            cmds.warning(self._tr("warn_pad_min").format(nway_node))
            return None
        geoms = cmds.deformer(nway_node, query=True, geometry=True) or []
        base_tr = None
        if geoms:
            parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
            base_tr = parents[0] if parents else geoms[0]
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
            print(self._tr("msg_pad_created").format(wc_node, nway_node))
            self.updateUI()
            return (wc_node, ctrl_loc, pad_grp)
        finally:
            cmds.undoInfo(closeChunk=True)

    def initPlugin(self):
        if not _ensure_plugin_loaded("weightController"):
            return None
        objs = cmds.ls(selection=True, type="transform") or []
        if len(objs) < 2:
            cmds.warning(self._tr("warn_sel"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            node = cmds.createNode("weightController")
            cmds.connectAttr(objs[-1] + ".translate", node + ".lc", force=True)
            for i, obj in enumerate(objs[:-1]):
                cmds.connectAttr(obj + ".translate", "{0}.v[{1}]".format(node, i), force=True)
            self.updateUI()
            return node
        finally:
            cmds.undoInfo(closeChunk=True)

    def connectOut(self, wc):
        if not self._require_node(wc):
            return
        om = self._target_menus.get(wc)
        target = cmds.optionMenu(om, query=True, value=True) if om and cmds.optionMenu(om, exists=True) else None
        if not target or target == "(none)" or not cmds.objExists(target):
            cmds.warning(self._tr("warn_nway"))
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
            print(self._tr("msg_conn").format(wc, target))
        finally:
            cmds.undoInfo(closeChunk=True)

    def disconnectWeightController(self, wc, target=None):
        if target is None:
            om = self._target_menus.get(wc)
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
            print(self._tr("msg_disconn").format(wc, target or "*"))
        finally:
            cmds.undoInfo(closeChunk=True)
        return count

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

    def deleteNode(self, node):
        if cmds.objExists(node):
            cmds.undoInfo(openChunk=True)
            try:
                cmds.delete(node)
            finally:
                cmds.undoInfo(closeChunk=True)
        self.updateUI()


def show():
    return UI_WeightController()
