# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for PoissonMLS deformer plugin (Maya 2014 - 2027).

Legacy usage:
    import ui_PoissonMLS as ui
    ui.UI_PoissonMLS()
"""

import os
import maya.cmds as cmds
import maya.mel as mel

DEFORMER_TYPES = ["PoissonMLS"]
OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "Poisson MLS Deformer",
        "how_title": "How to Use",
        "how_body": (
            "1. Select one or more control point transforms.\n"
            "2. Shift-select the target mesh to deform last.\n"
            "3. Click 'Create PoissonMLS' below and move the control points.\n"
            "   (Works with 1, 2, 3, or coplanar control points too!)"
        ),
        "create": "Create PoissonMLS",
        "paint": "Paint Weights",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "select": "Select",
        "add_ctl": "Add Selection as Controls",
        "reset_ctl": "Reset Rest Positions",
        "delete": "Delete",
        "remove": "Remove",
        "sec_basic": "MLS Settings",
        "sec_weights": "Weights",
        "sec_poisson": "Poisson / ARAP",
        "sec_ctls": "Control Points",
        "presets": "Presets:",
        "p_rigid": "Rigid",
        "p_sim": "Similarity",
        "p_aff": "Affine",
        "p_poisson": "Poisson Rigid",
        "empty": "No PoissonMLS deformer nodes in the current scene.",
        "warn_sel": "Select control point transforms first, then Shift-select the target mesh last.",
        "warn_ctl": "Select one or more transforms to add as control points.",
        "warn_missing": "Plugin 'PoissonMLS' could not be loaded for Maya {0}. Build it with 'python build.py'.",
        "msg_created": "Created PoissonMLS: {0}",
        "msg_reset": "Updated rest control point positions for {0}",
        "menu_create": "Create",
        "menu_samples": "Samples",
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
    },
    "ja": {
        "title": "Poisson MLS Deformer",
        "how_title": "使い方",
        "how_body": (
            "1. 制御点となるトランスフォームを複数（1個〜）選択します。\n"
            "2. 最後に Shift キーを押しながら変形対象メッシュを選択します。\n"
            "3. 「PoissonMLS を作成」を押して制御点を移動します。\n"
            "   （1〜3個や同一平面上の制御点にも対応しています）"
        ),
        "create": "PoissonMLS を作成",
        "paint": "ウェイトペイント",
        "refresh": "更新",
        "lang_btn": "EN",
        "select": "選択",
        "add_ctl": "選択を制御点追加",
        "reset_ctl": "初期位置を更新",
        "delete": "削除",
        "remove": "解除",
        "sec_basic": "MLS 設定",
        "sec_weights": "ウェイト設定",
        "sec_poisson": "Poisson / ARAP",
        "sec_ctls": "制御点一覧",
        "presets": "プリセット:",
        "p_rigid": "剛体",
        "p_sim": "相似",
        "p_aff": "アフィン",
        "p_poisson": "Poisson 剛体",
        "empty": "シーン内に PoissonMLS ノードがありません。",
        "warn_sel": "制御点を選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_ctl": "追加する制御点のトランスフォームを選択してください。",
        "warn_missing": "プラグイン 'PoissonMLS' を Maya {0} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_created": "PoissonMLS を作成しました: {0}",
        "msg_reset": "{0} の初期制御点位置を更新しました",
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


def _ensure_plugin_loaded(plugin_name="PoissonMLS", quiet=False):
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


def _notify(msg):
    try:
        if not cmds.about(batch=True):
            cmds.inViewMessage(amg=msg, pos="topCenter", fade=True, fadeStayTime=1800)
    except Exception:
        pass
    print(msg)


def _safe_attr_ctrl(node, attr, label):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrControlGrp(label=label, attribute=plug)


def _safe_slider(node, attr, label, mn, mx):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrFieldSliderGrp(
            label=label, attribute=plug, minValue=mn, maxValue=mx, columnWidth3=(155, 65, 160)
        )


def _world_translation(transform):
    try:
        m = cmds.getAttr(transform + ".worldMatrix[0]")
        return (m[12], m[13], m[14])
    except Exception:
        try:
            pos = cmds.xform(transform, query=True, worldSpace=True, rotatePivot=True)
            return (pos[0], pos[1], pos[2])
        except Exception:
            return (0.0, 0.0, 0.0)


class UI_PoissonMLS(object):
    uiID = "PoissonMLS"
    title = "PoissonMLS"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        _ensure_plugin_loaded("PoissonMLS", quiet=True)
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
            widthHeight=(480, 580),
            sizeable=True,
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        cmds.menuItem(label="PoissonMLS", command=lambda _x: self.initPlugin("PoissonMLS"))
        self._build_samples_menu()

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=3, adjustableColumn=1)
        cmds.text(label="<b>Poisson MLS Deformer</b>  (Maya 2014–2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=72, command=lambda _x: self._toggle_lang())
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("how_title"), collapsable=True, collapse=True, marginWidth=6, marginHeight=4)
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=2, columnWidth2=(230, 220))
        cmds.button(
            label=self._tr("create"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            command=lambda _x: self.initPlugin("PoissonMLS"),
        )
        cmds.button(label=self._tr("paint"), height=28, command=lambda _x: self._paint_weights())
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

    def _build_samples_menu(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return
        files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
        if not files:
            return
        cmds.menu(label=self._tr("menu_samples"), tearOff=True)
        for fname in files:
            cmds.menuItem(label=fname, command=lambda _x, fn=fname: self.loadSampleScene(fn))

    def loadSampleScene(self, filename=None, force=False):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            cmds.warning(self._tr("warn_no_sample").format(filename or "examples/"))
            return None
        if filename is None:
            files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
            if not files:
                cmds.warning(self._tr("warn_no_sample").format("*.ma"))
                return None
            filename = files[0]
        sample_path = os.path.join(ex_dir, str(filename))
        if not os.path.isfile(sample_path):
            cmds.warning(self._tr("warn_no_sample").format(sample_path))
            return None
        _ensure_plugin_loaded("PoissonMLS", quiet=True)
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
        if cmds.window(self.uiID, exists=True):
            self.updateUI()
        return sample_path

    def _paint_weights(self, target_node=None):
        deformer_types = ["PoissonMLS"]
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
        cmds.setParent(self._parentLayout)
        self._childLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        if not cmds.pluginInfo("PoissonMLS", query=True, loaded=True):
            cmds.text(label=self._tr("empty"), align="center", height=40)
            return
        nodes = cmds.ls(type="PoissonMLS") or []
        if not nodes:
            cmds.text(label=self._tr("empty"), align="center", height=40)
            return
        for node in nodes:
            self._build_node_card(node)

    def _build_node_card(self, node):
        cmds.setParent(self._childLayout)
        cmds.frameLayout(
            label="{0}  [PoissonMLS]".format(node),
            collapsable=True,
            collapse=False,
            marginWidth=6,
            marginHeight=6,
        )
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=4, columnWidth4=(64, 152, 130, 70))
        cmds.button(label=self._tr("select"), command=lambda _x, n=node: cmds.select(n, replace=True))
        cmds.button(label=self._tr("add_ctl"), command=lambda _x, n=node: self.addSelectedProbe(n, "PoissonMLS"))
        cmds.button(label=self._tr("reset_ctl"), command=lambda _x, n=node: self.resetControlPoints(n))
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=5, columnWidth5=(74, 72, 82, 72, 110))
        cmds.text(label=self._tr("presets"), align="left")
        cmds.button(label=self._tr("p_rigid"), command=lambda _x, n=node: self._apply_preset(n, "rigid"))
        cmds.button(label=self._tr("p_sim"), command=lambda _x, n=node: self._apply_preset(n, "sim"))
        cmds.button(label=self._tr("p_aff"), command=lambda _x, n=node: self._apply_preset(n, "aff"))
        cmds.button(label=self._tr("p_poisson"), command=lambda _x, n=node: self._apply_preset(n, "poisson"))
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_basic"), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "envelope", "Envelope")
        _safe_attr_ctrl(node, "MLSMode", "MLS Mode")
        _safe_attr_ctrl(node, "poisson", "Poisson")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_weights"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "weightMode", "Weight Mode")
        _safe_slider(node, "effectRadius", "Effect Radius", 0.001, 20.0)
        _safe_slider(node, "normExponent", "Norm Exponent", 0.1, 8.0)
        _safe_attr_ctrl(node, "normaliseWeight", "Normalise Weight")
        _safe_attr_ctrl(node, "areaWeighted", "Area Weight")
        _safe_attr_ctrl(node, "positiveWeight", "Positive Weight")
        _safe_attr_ctrl(node, "neighbourWeighting", "Neighbour Weighting")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_poisson"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_slider(node, "iteration", "Iteration", 1, 20)
        _safe_attr_ctrl(node, "tetMode", "Tet Mode")
        _safe_attr_ctrl(node, "constraintMode", "Constraint Mode")
        _safe_slider(node, "constraintWeight", "Constraint Weight", 1e-10, 100.0)
        _safe_slider(node, "constraintRadius", "Constraint Radius", 0.001, 10.0)
        cmds.setParent("..")
        cmds.setParent("..")

        indices = cmds.getAttr(node + ".cp", multiIndices=True) or []
        cmds.frameLayout(label="{0} ({1})".format(self._tr("sec_ctls"), len(indices)), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        for idx in indices:
            w_plug = "{0}.ctlw[{1}]".format(node, idx)
            alias = cmds.aliasAttr(w_plug, query=True)
            if not alias:
                alias = "ctl_{0}".format(idx)
            cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(340, 72))
            cmds.attrFieldSliderGrp(label=alias, minValue=0.0, maxValue=10.0, attribute=w_plug, columnWidth3=(145, 55, 130))
            cmds.button(label=self._tr("remove"), command=lambda _x, n=node, j=idx: self.deleteControl(n, j))
            cmds.setParent("..")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.setParent(self._childLayout)

    def _apply_preset(self, node, preset):
        cmds.undoInfo(openChunk=True)
        try:
            if preset == "rigid":
                cmds.setAttr(node + ".MLSMode", 5)      # MLS_RIGID + MLS_POSITIVE_DET
                cmds.setAttr(node + ".poisson", False)
            elif preset == "sim":
                cmds.setAttr(node + ".MLSMode", 6)      # MLS_SIM + MLS_POSITIVE_DET
                cmds.setAttr(node + ".poisson", False)
            elif preset == "aff":
                cmds.setAttr(node + ".MLSMode", 0)      # MLS_AFF
                cmds.setAttr(node + ".poisson", False)
            elif preset == "poisson":
                cmds.setAttr(node + ".MLSMode", 5)
                cmds.setAttr(node + ".poisson", True)
        except Exception as exc:
            cmds.warning(str(exc))
        finally:
            cmds.undoInfo(closeChunk=True)

    def initPlugin(self, deformerType="PoissonMLS"):
        if not _ensure_plugin_loaded(deformerType):
            return None
        transforms = cmds.ls(selection=True, type="transform") or []
        if not transforms:
            cmds.warning(self._tr("warn_sel"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(transforms[-1], replace=True)
            node = cmds.deformer(type=deformerType)[0]
            cmds.makePaintable(deformerType, "weights", attrType="multiFloat", shapeMode="deformer")
            if len(transforms) > 1:
                self.addProbe(node, deformerType, transforms[:-1])
            _notify(self._tr("msg_created").format(node))
            self.updateUI()
            return node
        finally:
            cmds.undoInfo(closeChunk=True)

    def addProbe(self, node, _deformerType, newProbes):
        try:
            if not cmds.pluginInfo("matrixNodes", query=True, loaded=True):
                cmds.loadPlugin("matrixNodes", quiet=True)
        except Exception as exc:
            cmds.warning("Failed to load matrixNodes plugin: {0}".format(exc))
            return
        existing = cmds.getAttr(node + ".cp", multiIndices=True) or []
        next_idx = (max(existing) + 1) if existing else 0
        for offset, tr in enumerate(newProbes):
            idx = next_idx + offset
            pos = _world_translation(tr)
            # Use decomposeMatrix for accurate world-space position even for parented transforms
            dm = cmds.createNode("decomposeMatrix", name="{0}_cp{1}_dm".format(node, idx))
            cmds.connectAttr(tr + ".worldMatrix[0]", dm + ".inputMatrix", force=True)
            cmds.setAttr("{0}.icp[{1}]".format(node, idx), pos[0], pos[1], pos[2], type="double3")
            cmds.connectAttr(tr + ".scaleX", "{0}.ctlw[{1}]".format(node, idx), force=True)
            safe_name = tr.replace("|", "_").replace(":", "_")
            try:
                cmds.aliasAttr("{0}_weight{1}".format(safe_name, idx), "{0}.ctlw[{1}]".format(node, idx))
            except Exception:
                pass
            cmds.connectAttr(dm + ".outputTranslate", "{0}.cp[{1}]".format(node, idx), force=True)

    def addSelectedProbe(self, node, deformerType="PoissonMLS"):
        newProbes = cmds.ls(selection=True, type="transform") or []
        if not newProbes:
            cmds.warning(self._tr("warn_ctl"))
            return
        cmds.undoInfo(openChunk=True)
        try:
            self.addProbe(node, deformerType, newProbes)
            self.updateUI()
        finally:
            cmds.undoInfo(closeChunk=True)

    def resetControlPoints(self, node):
        indices = cmds.getAttr(node + ".cp", multiIndices=True) or []
        cmds.undoInfo(openChunk=True)
        try:
            for idx in indices:
                val = cmds.getAttr("{0}.cp[{1}]".format(node, idx))[0]
                cmds.setAttr("{0}.icp[{1}]".format(node, idx), val[0], val[1], val[2], type="double3")
            cmds.dgdirty(node)
            _notify(self._tr("msg_reset").format(node))
        finally:
            cmds.undoInfo(closeChunk=True)

    def deleteControl(self, node, logical_idx):
        cp_plug = "{0}.cp[{1}]".format(node, logical_idx)
        cmds.undoInfo(openChunk=True)
        try:
            src_nodes = cmds.listConnections(cp_plug, source=True, destination=False) or []
            srcs = cmds.listConnections(cp_plug, plugs=True, source=True, destination=False) or []
            for s in srcs:
                cmds.disconnectAttr(s, cp_plug)
            for sn in src_nodes:
                if cmds.objExists(sn) and cmds.nodeType(sn) == "decomposeMatrix":
                    cmds.delete(sn)
            ctlw_plug = "{0}.ctlw[{1}]".format(node, logical_idx)
            w_srcs = cmds.listConnections(ctlw_plug, plugs=True, source=True, destination=False) or []
            for s in w_srcs:
                cmds.disconnectAttr(s, ctlw_plug)
            for attr in ("cp", "icp", "ctlw"):
                ap = "{0}.{1}[{2}]".format(node, attr, logical_idx)
                if cmds.objExists(ap):
                    try:
                        cmds.removeMultiInstance(ap, b=True)
                    except Exception:
                        pass
            self.updateUI()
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
    return UI_PoissonMLS()
