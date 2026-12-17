# SPDX-FileCopyrightText: 2009-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy
from bpy.types import (
    Panel,
    UIList,
)

from rna_prop_ui import PropertyPanel
from bl_ui.space_properties import PropertiesAnimationMixin

from bl_ui.properties_physics_common import (
    point_cache_ui,
    effector_weights_ui,
)

from bpy.app.translations import pgettext_iface as iface_


class SCENE_UL_keying_set_paths(UIList):
    def draw_item(self, _context, layout, _data, item, icon, _active_data, _active_propname, _index):
        # assert(isinstance(item, bpy.types.KeyingSetPath)
        kspath = item
        icon = layout.enum_item_icon(kspath, "id_type", kspath.id_type)
        # Do not make this one editable in uiList for now...
        layout.label(text=kspath.data_path, translate=False, icon_value=icon)


class SceneButtonsPanel:
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "scene"


class SCENE_PT_context_scene(SceneButtonsPanel, Panel):
    bl_label = ""
    bl_options = {'HIDE_HEADER'}

    def draw(self, context):
        layout = self.layout

        window = context.window

        layout.template_ID(window, "scene", new="scene.new", unlink="scene.delete")


class SCENE_PT_scene(SceneButtonsPanel, Panel):
    bl_label = "Scene"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False

        scene = context.scene

        layout.prop(scene, "camera")
        layout.prop(scene, "background_set")
        layout.prop(scene, "active_clip", text="Active Clip")


class SCENE_PT_unit(SceneButtonsPanel, Panel):
    bl_label = "Units"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout

        unit = context.scene.unit_settings

        layout.use_property_split = True
        layout.use_property_decorate = False

        layout.prop(unit, "system")

        col = layout.column()
        col.enabled = unit.system != 'NONE'
        col.prop(unit, "scale_length")
        col.prop(unit, "use_separate")

        col = layout.column()
        col.prop(unit, "system_rotation", text="Rotation")
        subcol = col.column()
        subcol.enabled = unit.system != 'NONE'
        subcol.prop(unit, "length_unit", text="Length")
        subcol.prop(unit, "mass_unit", text="Mass")
        subcol.prop(unit, "time_unit", text="Time")
        subcol.prop(unit, "temperature_unit", text="Temperature")


class SceneKeyingSetsPanel:

    @staticmethod
    def draw_keyframing_settings(context, layout, ks, ksp):
        SceneKeyingSetsPanel._draw_keyframing_setting(
            context, layout, ks, ksp, iface_("Needed"),
            "use_insertkey_override_needed", "use_insertkey_needed",
            userpref_fallback="use_auto_keyframe_insert_needed",
        )
        SceneKeyingSetsPanel._draw_keyframing_setting(
            context, layout, ks, ksp, iface_("Visual"),
            "use_insertkey_override_visual", "use_insertkey_visual",
            userpref_fallback="use_visual_keying",
        )

    @staticmethod
    def _draw_keyframing_setting(context, layout, ks, ksp, label, toggle_prop, prop, userpref_fallback=None):
        if ksp:
            item = ksp

            if getattr(ks, toggle_prop):
                owner = ks
                propname = prop
            else:
                owner = context.preferences.edit
                if userpref_fallback:
                    propname = userpref_fallback
                else:
                    propname = prop
        else:
            item = ks

            owner = context.preferences.edit
            if userpref_fallback:
                propname = userpref_fallback
            else:
                propname = prop

        row = layout.row(align=True)

        subrow = row.row(align=True)
        subrow.active = getattr(item, toggle_prop)

        if subrow.active:
            subrow.prop(item, prop, text=label)
        else:
            subrow.prop(owner, propname, text=label)

        row.prop(item, toggle_prop, text="", icon='STYLUS_PRESSURE', toggle=True)  # XXX: needs dedicated icon


class SCENE_PT_keying_sets(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Keying Sets"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout

        scene = context.scene

        row = layout.row()

        col = row.column()
        col.template_list("UI_UL_list", "keying_sets", scene, "keying_sets", scene.keying_sets, "active_index", rows=1)

        col = row.column(align=True)
        col.operator("anim.keying_set_add", icon='ADD', text="")
        col.operator("anim.keying_set_remove", icon='REMOVE', text="")

        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=False, even_rows=False, align=False)

        ks = scene.keying_sets.active
        if ks and ks.is_path_absolute:
            col = flow.column()
            col.prop(ks, "bl_description")

            subcol = flow.column()
            subcol.operator_context = 'INVOKE_DEFAULT'
            subcol.operator("anim.keying_set_export", text="Export to File").filepath = "keyingset.py"


class SCENE_PT_keyframing_settings(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Keyframing Settings"
    bl_parent_id = "SCENE_PT_keying_sets"

    @classmethod
    def poll(cls, context):
        ks = context.scene.keying_sets.active
        return (ks and ks.is_path_absolute)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        scene = context.scene
        ks = scene.keying_sets.active

        flow = layout.grid_flow(row_major=True, columns=0, even_columns=False, even_rows=False, align=True)

        col = flow.column(align=True)
        col.alignment = 'RIGHT'
        col.label(text="General Override")

        self.draw_keyframing_settings(context, col, ks, None)

        ksp = ks.paths.active
        if ksp:
            col.separator()

            col = flow.column(align=True)
            col.alignment = 'RIGHT'
            col.label(text="Active Set Override")

            self.draw_keyframing_settings(context, col, ks, ksp)


class SCENE_PT_keying_set_paths(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Active Keying Set"
    bl_parent_id = "SCENE_PT_keying_sets"

    @classmethod
    def poll(cls, context):
        ks = context.scene.keying_sets.active
        return (ks and ks.is_path_absolute)

    def draw(self, context):
        layout = self.layout

        scene = context.scene
        ks = scene.keying_sets.active

        row = layout.row()
        row.label(text="Paths:")

        row = layout.row()

        col = row.column()
        col.template_list("SCENE_UL_keying_set_paths", "", ks, "paths", ks.paths, "active_index", rows=1)

        col = row.column(align=True)
        col.operator("anim.keying_set_path_add", icon='ADD', text="")
        col.operator("anim.keying_set_path_remove", icon='REMOVE', text="")

        # TODO: 1) the template_any_ID needs to be fixed for the text alignment.
        #       2) use_property_decorate has to properly skip the non animatable properties.
        #          Properties affected with needless draw:
        #          group_method, template_any_ID drop-down, use_entire_array.

        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation (remove this later on).

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=False, even_rows=False, align=True)

        ksp = ks.paths.active
        if ksp:
            col = flow.column(align=True)
            col.alignment = 'RIGHT'

            col.template_any_ID(ksp, "id", "id_type", text="Target ID-Block")

            col.separator()

            col.template_path_builder(ksp, "data_path", ksp.id, text="Data Path")

            col = flow.column()

            col.prop(ksp, "use_entire_array", text="Array All Items")

            if not ksp.use_entire_array:
                col.prop(ksp, "array_index", text="Index")

            col.separator()

            col.prop(ksp, "group_method", text="F-Curve Grouping")
            if ksp.group_method == 'NAMED':
                col.prop(ksp, "group")


class SCENE_PT_audio(SceneButtonsPanel, Panel):
    bl_label = "Audio"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene

        flow = layout.grid_flow(row_major=True, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(scene, "audio_volume")

        col.separator()

        col = col.column(align=True)
        col.prop(scene, "audio_distance_model")
        col.prop(scene, "audio_doppler_speed", text="Doppler Speed")
        col.prop(scene, "audio_doppler_factor", text="Doppler Factor")

        col.separator()

        layout.operator("sound.bake_animation")


class SCENE_PT_physics(SceneButtonsPanel, Panel):
    bl_label = "Gravity"
    bl_options = {'DEFAULT_CLOSED'}

    def draw_header(self, context):
        self.layout.prop(context.scene, "use_gravity", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene

        layout.active = scene.use_gravity

        layout.prop(scene, "gravity")


class SCENE_PT_simulation(SceneButtonsPanel, Panel):
    bl_label = "Simulation"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene

        col = layout.column()
        col.prop(scene, "use_custom_simulation_range", text="Simulation Range")
        subcol = col.column(align=True)
        subcol.active = scene.use_custom_simulation_range
        subcol.prop(scene, "simulation_frame_start", text="Start")
        subcol.prop(scene, "simulation_frame_end", text="End")


class SCENE_PT_rigid_body_world(SceneButtonsPanel, Panel):
    bl_label = "Rigid Body World"
    bl_options = {'DEFAULT_CLOSED'}

    def draw_header(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world
        if rbw is not None:
            self.layout.prop(rbw, "enabled", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene
        rbw = scene.rigidbody_world

        if rbw is None:
            layout.operator("rigidbody.world_add")
        else:
            layout.operator("rigidbody.world_remove")


class RigidBodySubPanel(SceneButtonsPanel):
    bl_parent_id = "SCENE_PT_rigid_body_world"

    @classmethod
    def poll(cls, context):
        scene = context.scene
        return scene and scene.rigidbody_world


class SCENE_PT_rigid_body_world_settings(RigidBodySubPanel, Panel):
    bl_label = "Settings"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene
        rbw = scene.rigidbody_world

        if rbw:
            flow = layout.grid_flow(row_major=True, columns=0, even_columns=True, even_rows=False, align=True)

            col = flow.column()
            col.active = rbw.enabled

            col = col.column()
            col.prop(rbw, "collection")
            col.prop(rbw, "constraints")

            col = col.column()
            col.prop(rbw, "time_scale", text="Speed")

            col = flow.column()
            col.active = rbw.enabled
            col.prop(rbw, "use_split_impulse")

            col = col.column()
            col.prop(rbw, "substeps_per_frame")
            col.prop(rbw, "solver_iterations")


class SCENE_PT_rigid_body_cache(RigidBodySubPanel, Panel):
    bl_label = "Cache"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world

        point_cache_ui(self, rbw.point_cache, rbw.point_cache.is_baked is False and rbw.enabled, 'RIGID_BODY')


class SCENE_PT_rigid_body_field_weights(RigidBodySubPanel, Panel):
    bl_label = "Field Weights"
    bl_parent_id = "SCENE_PT_rigid_body_world"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world

        effector_weights_ui(self, rbw.effector_weights, 'RIGID_BODY')


class SCENE_PT_eevee_light_probes(SceneButtonsPanel, Panel):
    bl_label = "Light Probes"
    bl_options = {'DEFAULT_CLOSED'}
    COMPAT_ENGINES = {'BLENDER_EEVEE'}

    @classmethod
    def poll(cls, context):
        return (context.engine in cls.COMPAT_ENGINES)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        scene = context.scene
        props = scene.eevee

        col = layout.column()

        # TODO(fclem): Move to probe
        col.prop(props, "gi_cubemap_resolution", text="Spheres Resolution")

        row = col.row(align=True)
        row.operator("object.lightprobe_cache_bake", text="Bake All Light Probe Volumes").subset = 'ALL'
        row.operator("object.lightprobe_cache_free", text="", icon='TRASH').subset = 'ALL'


class SCENE_PT_animation(SceneButtonsPanel, PropertiesAnimationMixin, PropertyPanel, Panel):
    _animated_id_context_property = "scene"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False

        scene = context.scene

        col = layout.column(align=True)
        col.label(text="Scene")
        self.draw_action_and_slot_selector(context, col, scene)


def _supports_tessellation(obj):
    if obj.type == 'MESH':
        return obj.data.is_solid_model
    if obj.type in {'CURVE', 'SURFACE'}:
        cu = obj.data
        return cu.is_native_nurbs or (
            (obj.type == 'SURFACE' or cu.bevel_depth or cu.extrude or cu.bevel_object or cu.dimensions == '2D')
            and any(s.type == 'NURBS' for s in cu.splines)
        )
    return False


# Older executables can share the same scripts directory during a rollback.
try:
    from _bpy import _geometry_budget_participants
except ImportError:
    def _geometry_budget_participants(scene):
        return sum(1 for ob in scene.objects if ob.tessellation_use_scene and _supports_tessellation(ob))


_budget_counts = {}


def _refresh_budget(scene):
    members = [ob for ob in scene.objects if _supports_tessellation(ob) and ob.tessellation_use_scene]
    _budget_counts[scene.session_uid] = _geometry_budget_participants(scene)
    for ob in members:
        ob.update_tag(refresh={'DATA'})


def _update_budget(owner, _context):
    if isinstance(owner, bpy.types.Scene):
        _refresh_budget(owner)
    else:
        owner.update_tag(refresh={'DATA'})


def _update_inheritance(owner, _context):
    owner.update_tag(refresh={'DATA'})
    for scene in owner.users_scene:
        if (scene.tessellation_viewport > 0 and
                _budget_counts.get(scene.session_uid) != _geometry_budget_participants(scene)):
            _refresh_budget(scene)


@bpy.app.handlers.persistent
def _check_budget_members(scene, depsgraph):
    if scene.tessellation_viewport <= 0 or depsgraph.mode != 'VIEWPORT':
        return
    if not (depsgraph.id_type_updated('COLLECTION') or depsgraph.id_type_updated('SCENE') or
            depsgraph.id_type_updated('MESH') or depsgraph.id_type_updated('CURVE')):
        return
    count = _geometry_budget_participants(scene)
    if _budget_counts.setdefault(scene.session_uid, count) != count:
        _refresh_budget(scene)


# Stored values preserve old files. Positive numbers are custom targets, zero is
# the original display, and negative values encode a relative sampling density.
_detail_items = (
    ('LOW', "Low", "Use fewer samples for faster navigation", 25),
    ('MEDIUM', "Medium", "Reduce detail while keeping more of the curvature", 60),
    ('ORIGINAL', "Original", "Use the original resolution of each object", 0),
    ('HIGH', "High", "Use more samples for smoother curves", 200),
    ('CUSTOM', "Custom", "Choose an approximate triangle target", 1),
)


def _register_detail(owner, key, label, scope):
    name = "tessellation_" + key

    def get_detail(obj):
        value = getattr(obj, name)
        return 1 if value > 0 else -value

    def set_detail(obj, value):
        old = getattr(obj, name)
        if old > 0:
            setattr(obj, name + "_last", old)
        setattr(obj, name, getattr(obj, name + "_last") if value == 1 else -value)

    def get_target(obj):
        return max(1, getattr(obj, name))

    def set_target(obj, value):
        setattr(obj, name, value)

    setattr(owner, name, bpy.props.IntProperty(
        min=-200, max=2000000, default=0, options={'HIDDEN'},
        update=_update_budget if key == "viewport" else None))
    setattr(owner, name + "_last", bpy.props.IntProperty(
        min=1, max=2000000, default=10000, options={'HIDDEN'}))
    setattr(owner, name + "_detail", bpy.props.EnumProperty(
        name=label + " Detail", items=_detail_items, default='ORIGINAL',
        options=set(), get=get_detail, set=set_detail))
    setattr(owner, name + "_target", bpy.props.IntProperty(
        name=label + " Target", description=label + " triangle target " + scope +
        (". Affects final renders only" if key == "render" else ". Affects the 3D viewport"),
        min=1, max=2000000, soft_max=100000, options=set(), get=get_target, set=set_target))


def _draw_budget(layout, owner, context, obj, inherited=False):
    layout.use_property_decorate = False
    for key in ("viewport", "render"):
        name = "tessellation_" + key
        box = layout.box()
        if key == "viewport":
            box.label(text="3D Viewport", icon='VIEW3D')
        else:
            box.label(text="Final Render Only", icon='RENDER_STILL')
        controls = box.column(align=True)
        controls.enabled = not inherited
        controls.use_property_split = True
        controls.prop(owner, name + "_detail", text="Detail")
        if getattr(owner, name) > 0:
            controls.prop(owner, name + "_target", text="Triangle Target")
            box.label(text="Shared target" if isinstance(owner, bpy.types.Scene) else "Object target")
        if key == "viewport" and obj and _supports_tessellation(obj):
            if isinstance(owner, bpy.types.Scene) and not obj.tessellation_use_scene:
                box.label(text="Active object uses its own settings", icon='INFO')
            else:
                _show_detail(box, context, obj)
    if owner.tessellation_viewport > 0 or owner.tessellation_render > 0:
        row = layout.row()
        row.enabled = not inherited
        row.prop(owner, "tessellation_adaptive", text="Adaptive Custom Sampling")


def _show_detail(layout, context, obj):
    if not obj or not _supports_tessellation(obj):
        return
    if obj.type == 'MESH' and obj.mode == 'EDIT' and obj.modifiers:
        layout.label(text="Modifiers keep the edit preview unchanged", icon='INFO')
        return
    evaluated = obj.evaluated_get(context.evaluated_depsgraph_get())
    geometry = evaluated.evaluated_geometry()
    mesh = geometry.mesh if geometry else None
    if mesh is not None:
        # The unmodified edit cage can be a BMesh wrapper with no array data.
        if obj.type == 'MESH' and obj.mode == 'EDIT' and not len(mesh.polygons):
            mesh = obj.data
        count = len(mesh.loops) - 2 * len(mesh.polygons)
        layout.label(text=f"Preview   {count:,} triangles", icon='MESH_DATA')


class SCENE_PT_geometry_resolution(SceneButtonsPanel, Panel):
    bl_label = "Geometry Resolution"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def register(cls):
        for owner in (bpy.types.Scene, bpy.types.Object):
            scope = ("shared equally by solids and NURBS using scene settings"
                     if owner == bpy.types.Scene else "for this object")
            for key, label in (("viewport", "Viewport"), ("render", "Render")):
                _register_detail(owner, key, label, scope)
            owner.tessellation_adaptive = bpy.props.BoolProperty(
                name="Adaptive", description="Adjust sampling to surface shape when using a triangle target",
                default=True, options=set(), update=_update_budget)
        bpy.types.Object.tessellation_use_scene = bpy.props.BoolProperty(
            name="Use Scene Settings", description="Use the viewport and render detail from Scene Properties",
            default=True, options=set(), update=_update_inheritance)
        bpy.app.handlers.depsgraph_update_post.append(_check_budget_members)

    @classmethod
    def unregister(cls):
        bpy.app.handlers.depsgraph_update_post.remove(_check_budget_members)
        del bpy.types.Object.tessellation_use_scene
        for owner in (bpy.types.Object, bpy.types.Scene):
            for key in ("viewport", "render"):
                for suffix in ("_detail", "_target", "_last", ""):
                    delattr(owner, "tessellation_" + key + suffix)
            del owner.tessellation_adaptive
        _budget_counts.clear()

    def draw(self, context):
        self.layout.label(text="Solids and NURBS")
        _draw_budget(self.layout, context.scene, context, context.active_object)


class DATA_PT_tessellation(Panel):
    bl_label = "Tessellation"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = 'data'

    @classmethod
    def poll(cls, context):
        obj = context.object
        if not obj or not _supports_tessellation(obj):
            return False
        return obj.data == getattr(context, "mesh" if obj.type == 'MESH' else "curve", None)

    def draw(self, context):
        obj = context.object
        layout = self.layout
        layout.prop(obj, "tessellation_use_scene")
        owner = context.scene if obj.tessellation_use_scene else obj
        _draw_budget(layout, owner, context, obj, obj.tessellation_use_scene)


class SCENE_PT_custom_props(SceneButtonsPanel, PropertyPanel, Panel):
    _context_path = "scene"
    _property_type = bpy.types.Scene


classes = (
    SCENE_UL_keying_set_paths,
    SCENE_PT_context_scene,
    SCENE_PT_scene,
    SCENE_PT_unit,
    SCENE_PT_physics,
    SCENE_PT_simulation,
    SCENE_PT_keying_sets,
    SCENE_PT_keying_set_paths,
    SCENE_PT_keyframing_settings,
    SCENE_PT_audio,
    SCENE_PT_rigid_body_world,
    SCENE_PT_rigid_body_world_settings,
    SCENE_PT_rigid_body_cache,
    SCENE_PT_rigid_body_field_weights,
    SCENE_PT_eevee_light_probes,
    SCENE_PT_animation,
    SCENE_PT_geometry_resolution,
    DATA_PT_tessellation,
    SCENE_PT_custom_props,
)

if __name__ == "__main__":  # only for live edit.
    from bpy.utils import register_class
    for cls in classes:
        register_class(cls)
