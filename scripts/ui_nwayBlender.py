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
            "1. Select the source blend shape meshes first (same OR different topology!).\n"
            "2. Shift-select the target (base) mesh to deform last.\n"
            "3. Click 'Create nwayBlender' below.\n"
            "4. For arbitrary meshes, auto-correspondence runs automatically (Non-Rigid ARAP ICP\n"
            "   or UV-space). Use 'Suggest LM' -> drag target locators -> 'Apply LM' for semi-auto\n"
            "   guidance, or 'Bake Reg' to inspect the registered mesh.\n"
            "5. (Optional) Select polygon vertex handles + a controller transform last\n"
            "   and click 'Create WeightController' to drive weights interactively."
        ),
        "create_nway": "Create nwayBlender",
        "create_wc": "Create WeightController",
        "paint": "Paint Weights",
        "vcol": "Toggle Vertex Color",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "select": "Select",
        "add_mesh": "Add Selected Meshes",
        "delete": "Delete",
        "remove": "Remove",
        "connect_nway": "Connect to N-Way:",
        "connect_btn": "Connect",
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
        "warn_sel_nway": "Select blend source mesh(es) first, then Shift-select the target mesh last.",
        "warn_sel_wc": "Select vertex handle transforms first, then Shift-select the controller transform last.",
        "warn_sel_lm": "Select matching vertices on both the base mesh and blend source mesh.",
        "warn_no_lm_grp": "No landmark locator group found for index {0}. Click 'Suggest LM' first.",
        "warn_no_reg": "No registered point cache found for index {0}. Evaluate the deformer first.",
        "warn_missing": "Plugin '{0}' could not be loaded for Maya {1}. Build it with 'python build.py' or check MAYA_PLUG_IN_PATH.",
        "msg_created": "Created {0}: {1}",
        "msg_connected": "Connected {0} -> {1}",
        "msg_rebound": "Triggered correspondence recompute on {0}",
        "msg_lm_added": "Added {0} landmark pair(s) to {1}[{2}]",
        "msg_lm_suggested": "Created {0} landmark locator pair(s): {1}",
        "msg_lm_applied": "Applied {0} landmark pair(s) to {1}[{2}]",
        "msg_lm_cleared": "Cleared landmarks on {0}[{1}]",
        "msg_baked": "Baked registered mesh: {0}",
        "menu_create": "Create",
        "menu_samples": "Samples",
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
    },
    "ja": {
        "title": "N-Way Blender",
        "how_title": "使い方",
        "how_body": (
            "1. 最初にブレンド元の形状メッシュ（同一トポロジ・異トポロジどちらも可）を複数選択します。\n"
            "2. 最後に Shift キーを押しながら変形対象（ベース）メッシュを選択します。\n"
            "3. 「nwayBlender を作成」をクリックします。\n"
            "4. 頂点数やトポロジが異なるメッシュは自動対応付け（非剛体 ARAP ICP / UV空間）されます。\n"
            "   半自動調整する場合は「LM提案」→ターゲット側ロケーター移動→「LM適用」、\n"
            "   確認・手修正には「登録メッシュ作成」を使用してください。\n"
            "5. （任意）頂点ハンドル＋最後にコントローラを選択して\n"
            "   「WeightController を作成」すると重心座標で対話的に操作できます。"
        ),
        "create_nway": "nwayBlender を作成",
        "create_wc": "WeightController を作成",
        "paint": "ウェイトペイント",
        "vcol": "頂点カラー表示切替",
        "refresh": "更新",
        "lang_btn": "EN",
        "select": "選択",
        "add_mesh": "選択メッシュを追加",
        "delete": "削除",
        "remove": "解除",
        "connect_nway": "接続先 N-Way:",
        "connect_btn": "接続",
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
        "warn_sel_nway": "ブレンド元メッシュを選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_sel_wc": "頂点ハンドルを選択し、最後にコントローラを Shift+選択してください。",
        "warn_sel_lm": "ベースメッシュとブレンド元メッシュの対応頂点をそれぞれ選択してください。",
        "warn_no_lm_grp": "インデックス {0} のランドマークグループが見つかりません。先に「LM提案」を押してください。",
        "warn_no_reg": "インデックス {0} の登録済み頂点キャッシュがありません。先にデフォーマを評価してください。",
        "warn_missing": "プラグイン '{0}' を Maya {1} で読み込めませんでした。'python build.py' でビルドするか MAYA_PLUG_IN_PATH を確認してください。",
        "msg_created": "{0} を作成しました: {1}",
        "msg_connected": "{0} を {1} に接続しました",
        "msg_rebound": "{0} の対応再計算を実行しました",
        "msg_lm_added": "{1}[{2}] に {0} 組のランドマークを追加しました",
        "msg_lm_suggested": "{0} 組のランドマークロケーターを作成しました: {1}",
        "msg_lm_applied": "{1}[{2}] に {0} 組のランドマークを適用しました",
        "msg_lm_cleared": "{0}[{1}] のランドマークを消去しました",
        "msg_baked": "登録済みメッシュを作成しました: {0}",
        "menu_create": "Create",
        "menu_samples": "サンプル",
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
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


def _safe_attr_ctrl(node, attr, label):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrControlGrp(label=label, attribute=plug)


def _safe_slider(node, attr, label, mn, mx):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrFieldSliderGrp(
            label=label, attribute=plug, minValue=mn, maxValue=mx, columnWidth3=(165, 65, 160)
        )


def _toggle_vertex_colors():
    targets = cmds.ls(selection=True, type="transform") or []
    if not targets and cmds.pluginInfo("nwayBlender", query=True, loaded=True):
        for n in cmds.ls(type="nwayBlender") or []:
            targets.extend(cmds.deformer(n, query=True, geometry=True) or [])
    for t in targets:
        shape = _get_mesh_shape(t)
        if not shape:
            continue
        cur = cmds.getAttr(shape + ".displayColors")
        cmds.setAttr(shape + ".displayColors", not cur)
        if not cur:
            try:
                cmds.polyOptions(shape, colorShadedDisplay=True, colorMaterialChannel="emission")
            except Exception:
                pass


class UI_NwayBlender(object):
    uiID = "NwayBlender"
    title = "NwayBlenderPlugin"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        _ensure_plugin_loaded("nwayBlender", quiet=True)
        _ensure_plugin_loaded("weightController", quiet=True)
        self._wc_menus = {}
        if not cmds.about(batch=True):
            self._build_window()

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(
            self.uiID,
            title=self._tr("title"),
            menuBar=True,
            widthHeight=(520, 660),
            sizeable=True,
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        cmds.menuItem(label="nwayBlender", command=lambda _x: self.initPlugin("nwayBlender"))
        cmds.menuItem(label="weightController", command=lambda _x: self.createWeightController())
        self._build_samples_menu()

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=3, adjustableColumn=1)
        cmds.text(label="<b>N-Way Blender</b>  (Maya 2014-2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=72, command=lambda _x: self._toggle_lang())
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("how_title"), collapsable=True, collapse=True, marginWidth=6, marginHeight=4)
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(245, 245))
        cmds.button(
            label=self._tr("create_nway"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            command=lambda _x: self.initPlugin("nwayBlender"),
        )
        cmds.button(
            label=self._tr("create_wc"),
            height=28,
            backgroundColor=(0.28, 0.48, 0.40),
            command=lambda _x: self.createWeightController(),
        )
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=2, columnWidth2=(245, 245))
        cmds.button(label=self._tr("paint"), command=lambda _x: self._paint_weights())
        cmds.button(label=self._tr("vcol"), command=lambda _x: _toggle_vertex_colors())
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
            if target_node and cmds.objExists(target_node) and cmds.nodeType(target_node) in deformer_types:
                candidates.append((cmds.nodeType(target_node), target_node))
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
                cmds.rowLayout(numberOfColumns=5, adjustableColumn=3, columnWidth5=(96, 150, 115, 64, 56))
                cmds.button(label=self._tr("move_handle"), backgroundColor=(0.22, 0.48, 0.42), command=lambda _x, w=wc: self.selectControllerHandle(w))
                cmds.text(label=wc_label, align="left")
                om = cmds.optionMenu(label="")
                if nway_nodes:
                    for nw in nway_nodes:
                        cmds.menuItem(label=nw)
                else:
                    cmds.menuItem(label="(none)")
                self._wc_menus[wc] = om
                cmds.button(label=self._tr("connect_btn"), command=lambda _x, w=wc: self._connect_wc(w))
                cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), command=lambda _x, w=wc: self.deleteNode(w))
                cmds.setParent("..")
            cmds.setParent("..")
            cmds.setParent("..")

        if not nway_nodes and not wc_nodes:
            cmds.text(label=self._tr("empty"), align="center", height=40)

    def _build_nway_card(self, node):
        cmds.setParent(self._childLayout)
        cmds.frameLayout(
            label="{0}  [nwayBlender]".format(node),
            collapsable=True,
            collapse=False,
            marginWidth=6,
            marginHeight=6,
        )
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=3, columnWidth3=(72, 160, 72))
        cmds.button(label=self._tr("select"), command=lambda _x, n=node: cmds.select(n, replace=True))
        cmds.button(label=self._tr("add_mesh"), command=lambda _x, n=node: self.addBlendMeshes(n))
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=5, columnWidth5=(74, 86, 98, 86, 76))
        cmds.text(label=self._tr("presets"), align="left")
        cmds.button(label=self._tr("p_lie"), command=lambda _x, n=node: cmds.setAttr(n + ".blendMode", 0))
        cmds.button(label=self._tr("p_quat"), command=lambda _x, n=node: cmds.setAttr(n + ".blendMode", 5))
        cmds.button(label=self._tr("p_log3"), command=lambda _x, n=node: cmds.setAttr(n + ".blendMode", 3))
        cmds.button(label=self._tr("p_linear"), command=lambda _x, n=node: cmds.setAttr(n + ".blendMode", 10))
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_basic"), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "envelope", "Envelope")
        _safe_attr_ctrl(node, "blendMode", "Blend Mode")
        _safe_attr_ctrl(node, "tetMode", "Tet Mode")
        _safe_slider(node, "iteration", "Iteration", 1, 50)
        _safe_attr_ctrl(node, "areaWeighted", "Area Weight")
        _safe_attr_ctrl(node, "rotationConsistency", "Rotation Consistency")
        _safe_slider(node, "initRotation", "Global Rotation", -720.0, 720.0)
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_corr"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "correspondenceMode", "Correspondence Mode")
        _safe_attr_ctrl(node, "preAlignMode", "Pre-Align Mode")
        _safe_attr_ctrl(node, "keepTargetPose", "Keep Target Pose")
        _safe_attr_ctrl(node, "liveSurfaceTracking", "Live Surface Tracking")
        _safe_slider(node, "correspondenceIterations", "ICP Iterations", 1, 200)
        _safe_slider(node, "correspondenceStiffness", "ARAP Stiffness", 0.01, 50.0)
        _safe_slider(node, "normalThreshold", "Normal Threshold", -1.0, 0.95)
        _safe_slider(node, "landmarkWeight", "Landmark Weight", 0.0, 1000.0)
        cmds.button(
            label=self._tr("rebind"),
            height=24,
            backgroundColor=(0.28, 0.44, 0.52),
            command=lambda _x, n=node: self.rebindCorrespondence(n),
        )
        cmds.setParent("..")
        cmds.setParent("..")

        base_tr = _get_base_transform(node)
        base_shape = _get_mesh_shape(base_tr) if base_tr else None
        base_vcount = cmds.polyEvaluate(base_shape, vertex=True) if base_shape else 0

        indices = cmds.getAttr(node + ".blendMesh", multiIndices=True) or []
        cmds.frameLayout(label="{0} ({1})".format(self._tr("sec_weights"), len(indices)), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)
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
            cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(380, 68))
            cmds.attrFieldSliderGrp(label=alias, minValue=-1.0, maxValue=2.0, attribute=bw_plug, columnWidth3=(145, 55, 160))
            cmds.button(label=self._tr("remove"), command=lambda _x, n=node, j=idx: self.removeBlendMesh(n, j))
            cmds.setParent("..")

            if badge:
                cmds.text(label="    " + badge, align="left")

            cmds.rowLayout(numberOfColumns=5, columnWidth5=(86, 86, 86, 82, 102))
            cmds.button(label=self._tr("add_lm"), height=20, command=lambda _x, n=node, j=idx: self.addLandmarkFromSelection(n, j))
            cmds.button(label=self._tr("suggest_lm"), height=20, command=lambda _x, n=node, j=idx: self.suggestLandmarks(n, j))
            cmds.button(label=self._tr("apply_lm"), height=20, command=lambda _x, n=node, j=idx: self.applyLandmarkLocators(n, j))
            cmds.button(label=self._tr("clear_lm"), height=20, command=lambda _x, n=node, j=idx: self.clearLandmarks(n, j))
            cmds.button(label=self._tr("bake_reg"), height=20, command=lambda _x, n=node, j=idx: self.bakeRegisteredMesh(n, j))
            cmds.setParent("..")
            cmds.setParent("..")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_vis"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "visualiseEnergy", "Visualise Energy")
        _safe_slider(node, "visualisationMultiplier", "Multiplier", 0.001, 100.0)
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.setParent(self._childLayout)

    # ------------------------------------------------------------------
    # Core creation & blend mesh management
    # ------------------------------------------------------------------
    def initPlugin(self, deformerType="nwayBlender"):
        if not _ensure_plugin_loaded(deformerType):
            return None
        meshes = cmds.ls(selection=True, type="transform") or []
        if not meshes:
            cmds.warning(self._tr("warn_sel_nway"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(meshes[-1], replace=True)
            deformer = cmds.deformer(type=deformerType)[0]
            cmds.makePaintable(deformerType, "weights", attrType="multiFloat", shapeMode="deformer")
            if len(meshes) > 1:
                self._attach_meshes(deformer, meshes[:-1])
            _notify(self._tr("msg_created").format(deformerType, deformer))
            self.updateUI()
            return deformer
        finally:
            cmds.undoInfo(closeChunk=True)

    def _attach_meshes(self, deformer, src_transforms):
        existing = cmds.getAttr(deformer + ".blendMesh", multiIndices=True) or []
        next_idx = (max(existing) + 1) if existing else 0
        for offset, tr in enumerate(src_transforms):
            shape = _get_mesh_shape(tr)
            if not shape:
                continue
            idx = next_idx + offset
            cmds.setAttr("{0}.bw[{1}]".format(deformer, idx), 0.0)
            cmds.connectAttr(shape + ".outMesh", "{0}.blendMesh[{1}]".format(deformer, idx), force=True)
            safe_name = tr.replace("|", "_").replace(":", "_")
            try:
                cmds.aliasAttr(safe_name, "{0}.bw[{1}]".format(deformer, idx))
            except Exception:
                pass

    def addBlendMeshes(self, node):
        meshes = cmds.ls(selection=True, type="transform") or []
        if not meshes:
            cmds.warning(self._tr("warn_sel_nway"))
            return
        cmds.undoInfo(openChunk=True)
        try:
            self._attach_meshes(node, meshes)
            self.updateUI()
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
            cmds.warning("Selection order tracking is off (selectPref -trackSelectionOrder true); adding only 1 pair to avoid mismatching vertices.")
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
            try:
                if cmds.objExists(node + ".envelope"):
                    cmds.setAttr(node + ".envelope", 0.0)
                new_tr = cmds.duplicate(base_tr, name=new_name)[0]
            finally:
                if cmds.objExists(node + ".envelope"):
                    cmds.setAttr(node + ".envelope", prev_env)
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

    def _connect_wc(self, wc):
        om = self._wc_menus.get(wc)
        if not om or not cmds.optionMenu(om, exists=True):
            return
        target = cmds.optionMenu(om, query=True, value=True)
        if not target or target == "(none)" or not cmds.objExists(target):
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
            _notify(self._tr("msg_connected").format(wc, target))
        finally:
            cmds.undoInfo(closeChunk=True)

    def deleteNode(self, node):
        if cmds.objExists(node):
            cmds.undoInfo(openChunk=True)
            try:
                cmds.delete(node)
            finally:
                cmds.undoInfo(closeChunk=True)
        self.updateUI()

    def updateUI(self):
        if cmds.about(batch=True) or not self._childLayout:
            return
        if cmds.columnLayout(self._childLayout, exists=True):
            cmds.deleteUI(self._childLayout)
        self.createUISet()


def show():
    return UI_NwayBlender()
