# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for WeightController plugin (Maya 2014 - 2027).

Legacy usage:
    import ui_weightController
    ui_weightController.UI_WeightController()
"""

import os
import maya.cmds as cmds

OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "Weight Controller",
        "how": "Select vertex handle transforms first, then Shift-select the controller transform last, and click Create.",
        "create": "Create WeightController",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "select": "Select",
        "delete": "Delete",
        "connect": "Connect Out -> N-Way",
        "move_handle": "Move Handle",
        "menu_samples": "Samples",
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
        "empty": "No weightController nodes in the current scene.",
        "warn_sel": "Select vertex handle transforms first, then Shift-select the controller transform last.",
        "warn_nway": "No nwayBlender node found in the scene.",
        "warn_missing": "Plugin 'weightController' could not be loaded for Maya {0}. Build it with 'python build.py'.",
        "msg_conn": "Connected {0} -> {1}",
    },
    "ja": {
        "title": "Weight Controller",
        "how": "頂点ハンドルとなるオブジェクトを順に選択し、最後にコントローラを Shift+選択して「作成」を押します。",
        "create": "WeightController を作成",
        "refresh": "更新",
        "lang_btn": "EN",
        "select": "選択",
        "delete": "削除",
        "connect": "N-Way に接続",
        "move_handle": "操作ハンドル",
        "menu_samples": "サンプル",
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
        "empty": "シーン内に weightController ノードがありません。",
        "warn_sel": "頂点ハンドルを選択し、最後にコントローラを Shift+選択してください。",
        "warn_nway": "シーン内に nwayBlender ノードがありません。",
        "warn_missing": "プラグイン 'weightController' を Maya {0} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_conn": "{0} を {1} に接続しました",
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
        _ensure_plugin_loaded("weightController", quiet=True)
        self._target_menus = {}
        if not cmds.about(batch=True):
            self._build_window()

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(self.uiID, title=self._tr("title"), menuBar=True, widthHeight=(420, 320), sizeable=True)
        cmds.menu(label="Plugin", tearOff=True)
        cmds.menuItem(label="Create", command=lambda _x: self.initPlugin())
        self._build_samples_menu()

        root = cmds.columnLayout(adjustableColumn=True, rowSpacing=6, columnOffset=("both", 6))
        cmds.rowLayout(numberOfColumns=3, adjustableColumn=1)
        cmds.text(label="<b>Weight Controller</b>", align="left")
        cmds.button(label=self._tr("refresh"), width=68, command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=68, command=lambda _x: self._toggle_lang())
        cmds.setParent("..")

        cmds.text(label=self._tr("how"), align="left", wordWrap=True)
        cmds.button(label=self._tr("create"), height=28, backgroundColor=(0.28, 0.48, 0.40), command=lambda _x: self.initPlugin())
        cmds.separator(style="in")

        self._parentLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        self.createUISet()
        cmds.showWindow(win)

    def _toggle_lang(self):
        self.lang = "ja" if self.lang == "en" else "en"
        cmds.optionVar(stringValue=(OPT_LANG, self.lang))
        self._build_window()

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
            return
        for wc in wcs:
            cmds.frameLayout(label=wc, collapsable=True, marginWidth=4, marginHeight=4)
            cmds.columnLayout(adjustableColumn=True, rowSpacing=3)
            cmds.rowLayout(numberOfColumns=2, adjustableColumn=1)
            om = cmds.optionMenu(label="Target")
            if nways:
                for nw in nways:
                    cmds.menuItem(label=nw)
            else:
                cmds.menuItem(label="(none)")
            self._target_menus[wc] = om
            cmds.button(label=self._tr("connect"), command=lambda _x, w=wc: self.connectOut(w))
            cmds.setParent("..")
            cmds.rowLayout(numberOfColumns=3, columnWidth3=(135, 120, 125))
            cmds.button(label=self._tr("move_handle"), backgroundColor=(0.22, 0.48, 0.42), command=lambda _x, w=wc: self.selectControllerHandle(w))
            cmds.button(label=self._tr("select"), command=lambda _x, w=wc: cmds.select(w, replace=True))
            cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), command=lambda _x, w=wc: self.deleteNode(w))
            cmds.setParent("..")
            cmds.setParent("..")
            cmds.setParent("..")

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
        om = self._target_menus.get(wc)
        target = cmds.optionMenu(om, query=True, value=True) if om and cmds.optionMenu(om, exists=True) else None
        if not target or target == "(none)" or not cmds.objExists(target):
            cmds.warning(self._tr("warn_nway"))
            return
        indices = cmds.getAttr(target + ".blendMesh", multiIndices=True) or []
        cmds.undoInfo(openChunk=True)
        try:
            for idx in indices:
                cmds.connectAttr(
                    "{0}.outputs[{1}]".format(wc, idx),
                    "{0}.blendWeight[{1}]".format(target, idx),
                    force=True,
                )
            print(self._tr("msg_conn").format(wc, target))
        finally:
            cmds.undoInfo(closeChunk=True)

    def updateUI(self):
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
