/* SPDX-FileCopyrightText: 2008 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edinterface
 *
 * Floating Persistent Region
 */

#include <cstring>

#include "MEM_guardedalloc.h"

#include "DNA_screen_types.h"
#include "DNA_userdef_types.h"
#include "DNA_workspace_types.h"

#include "BLI_listbase.h"
#include "BLI_rect.h"
#include "BLI_string_utf8.h"
#include "BLI_utildefines.h"

#include "BKE_context.hh"
#include "BKE_screen.hh"

#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "UI_interface_layout.hh"
#include "UI_view2d.hh"

#include "BLT_translation.hh"

#include "ED_screen.hh"

#include "GPU_framebuffer.hh"
#include "interface_intern.hh"

namespace blender::ui {

/* -------------------------------------------------------------------- */
/** \name Utilities
 * \{ */

/**
 * Return the index of `region` of other regions in the area (of the same type).
 */
static int area_calc_region_type_index(const ScrArea *area, const ARegion *region)
{
  const int region_type = region->regiontype;
  int index = 0;
  for (const ARegion &region_iter : area->regionbase) {
    if (region_iter.regiontype != region_type) {
      continue;
    }
    if (&region_iter == region) {
      return index;
    }
    index += 1;
  }

  /* Bad input as the `region` was not found in the `area`,
   * -1 causes the first to be returned. */
  BLI_assert_unreachable();
  return -1;
}

/**
 * Find the areas region by type and index, or just by type (if the index isn't found).
 */
static ARegion *area_find_region_by_type_and_index_hint(const ScrArea *area,
                                                        const short region_type,
                                                        int index_hint)
{
  ARegion *region_match_type = nullptr;
  /* Any negative values can return the first match. */
  index_hint = std::max(0, index_hint);
  int index = 0;
  for (ARegion &region : area->regionbase) {
    if (region.regiontype != region_type) {
      continue;
    }
    if (index == index_hint) {
      region_match_type = &region;
      break;
    }
    if (region_match_type == nullptr) {
      region_match_type = &region;
    }
    index += 1;
  }
  return region_match_type;
}

struct HudToolContext {
  char idname[64] = "";
  int mode = -1;

  bool operator==(const HudToolContext &other) const
  {
    return mode == other.mode && STREQ(idname, other.idname);
  }
};

static HudToolContext hud_tool_context(const bContext *C)
{
  HudToolContext context;
  const ScrArea *area = CTX_wm_area(C);
  if (area && area->spacetype == SPACE_VIEW3D) {
    context.mode = CTX_data_mode_enum(C);
    if (const bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
      STRNCPY_UTF8(context.idname, tool->idname);
    }
  }
  return context;
}

struct HudRegionData {
  short regionid;
  /** An interactive panel can stay open while viewport tools change the undo history. */
  char panel_id[64];
  /** The active viewport tool when the panel was opened. */
  HudToolContext tool_context;
  int2 drag_offset;
  int panel_left;
  bool panel_left_valid;
  int panel_top;
  bool panel_top_valid;
  /**
   * The region index of this region type in the `area`.
   * When this cannot be resolved, use the first region of `regionid`.
   *
   * This is needed because it's possible the index is no longer available
   * if exiting quad-view in the 3D viewport after performing an operation for example.
   * so in this case use the first region.
   */
  int region_index_hint;
};

static bool last_redo_poll(const bContext *C, short region_type, int region_index_hint)
{
  wmOperator *op = WM_operator_last_redo(C);
  if (op == nullptr) {
    return false;
  }

  bool success = false;
  {
    /* Make sure that we are using the same region type as the original
     * operator call. Otherwise we would be polling the operator with the
     * wrong context.
     */
    ScrArea *area = CTX_wm_area(C);
    ARegion *region_op = (region_type != -1) ? area_find_region_by_type_and_index_hint(
                                                   area, region_type, region_index_hint) :
                                               nullptr;
    ARegion *region_prev = CTX_wm_region(C);
    CTX_wm_region_set(const_cast<bContext *>(C), region_op);

    if (WM_operator_repeat_check(C, op) && WM_operator_ui_poll(op->type, op->ptr)) {
      success = WM_operator_poll(const_cast<bContext *>(C), op->type);
    }
    CTX_wm_region_set(const_cast<bContext *>(C), region_prev);
  }
  return success;
}

static void hud_region_hide(ARegion *region)
{
  region->flag |= RGN_FLAG_HIDDEN;
  region->runtime->visible = false;
  region->runtime->do_draw = 0;
  /* Avoids setting 'AREA_FLAG_REGION_SIZE_UPDATE'
   * since other regions don't depend on this. */
  BLI_rcti_init(&region->winrct, 0, 0, 0, 0);
}

static ARegion *hud_region_find(const ScrArea *area, const bool pinned)
{
  if (area) {
    for (ARegion &region : area->regionbase) {
      if (region.regiontype == RGN_TYPE_HUD && bool(region.flag & RGN_FLAG_HUD_PINNED) == pinned) {
        return &region;
      }
    }
  }
  return nullptr;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Redo Panel
 * \{ */

static constexpr char redo_panel_id[] = "OPERATOR_PT_redo";
static constexpr char redo_right_panel_id[] = "OPERATOR_PT_redo_right";

static bool hud_panel_operator_redo_poll(const bContext *C, PanelType *pt)
{
  ARegion *region = CTX_wm_region(C);
  if (region && region->regiontype == RGN_TYPE_HUD && !(region->flag & RGN_FLAG_HUD_PINNED) &&
      bool(region->flag & RGN_FLAG_FLOAT_ALIGN_RIGHT) == STREQ(pt->idname, redo_right_panel_id))
  {
    HudRegionData *hrd = static_cast<HudRegionData *>(region->regiondata);
    if (hrd != nullptr) {
      return !hrd->panel_id[0] && last_redo_poll(C, hrd->regionid, hrd->region_index_hint);
    }
  }
  return false;
}

static void hud_panel_operator_redo_draw_header(const bContext *C, Panel *panel)
{
  wmOperator *op = WM_operator_last_redo(C);
  const std::string opname = WM_operatortype_name(op->type, op->ptr);
  panel_drawname_set(panel, opname);
}

static void hud_panel_operator_redo_draw(const bContext *C, Panel *panel)
{
  wmOperator *op = WM_operator_last_redo(C);
  if (op == nullptr) {
    return;
  }
  if (!WM_operator_check_ui_enabled(C, op->type->name)) {
    panel->layout->enabled_set(false);
  }
  Layout &col = panel->layout->column(false);
  /* Redo HUD is a kind of popup, use persistent layout panel states for the redo operator. */
  panel->runtime->layout_panel_states_storage = &popup_persistent_layout_panel_states(
      op->type->idname);
  template_operator_redo_properties(&col, C);
}

static void hud_panels_register(ARegionType *art, int space_type, int region_type)
{
  for (const bool right : {false, true}) {
    PanelType *pt = MEM_new_zeroed<PanelType>(__func__);
    STRNCPY_UTF8(pt->idname, right ? redo_right_panel_id : redo_panel_id);
    STRNCPY_UTF8(pt->label, N_("Redo"));
    STRNCPY_UTF8(pt->translation_context, BLT_I18NCONTEXT_DEFAULT_BPYRNA);
    pt->draw_header = hud_panel_operator_redo_draw_header;
    pt->draw = hud_panel_operator_redo_draw;
    pt->poll = hud_panel_operator_redo_poll;
    pt->space_type = space_type;
    pt->region_type = region_type;
    if (!right) {
      pt->flag |= PANEL_TYPE_DEFAULT_CLOSED;
    }
    BLI_addtail(&art->paneltypes, pt);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Callbacks for Floating Region
 * \{ */

struct HudDrag {
  int2 mouse_start;
  int2 offset_start;
};

static void hud_drag_free(bContext * /*C*/, void *userdata)
{
  MEM_delete(static_cast<HudDrag *>(userdata));
}

static int hud_drag_modal(bContext *C, const wmEvent *event, void *userdata)
{
  const auto &drag = *static_cast<HudDrag *>(userdata);
  ARegion *region = CTX_wm_region(C);
  ScrArea *area = CTX_wm_area(C);
  auto *data = region && region->regiontype == RGN_TYPE_HUD ?
                   static_cast<HudRegionData *>(region->regiondata) :
                   nullptr;
  const bool active = area && data && data->panel_id[0] && !(region->flag & RGN_FLAG_HIDDEN);
  const bool cancel = ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE) && event->val == KM_PRESS;
  const bool release = event->type == LEFTMOUSE && event->val == KM_RELEASE;
  if (active && (event->type == MOUSEMOVE || cancel)) {
    data->drag_offset = cancel ? drag.offset_start :
                                 drag.offset_start + int2(event->xy) - drag.mouse_start;
    data->panel_left_valid = false;
    data->panel_top_valid = false;
    ED_area_tag_region_size_update(area, region);
    ED_area_update_region_sizes(CTX_wm_manager(C), CTX_wm_window(C), area);
    ED_area_tag_redraw(area);
  }
  if (!active || cancel || release || event->type == WINDEACTIVATE) {
    wmWindow *win = CTX_wm_window(C);
    WM_event_remove_ui_handler(
        &win->runtime->modalhandlers, hud_drag_modal, hud_drag_free, userdata, true);
    hud_drag_free(C, userdata);
  }
  return active && (event->type == MOUSEMOVE || release || cancel) ? WM_UI_HANDLER_BREAK :
                                                                      WM_UI_HANDLER_CONTINUE;
}

static int hud_drag_start(bContext *C, const wmEvent *event, void * /*userdata*/)
{
  ARegion *region = CTX_wm_region(C);
  if (!region || event->type != LEFTMOUSE || event->val != KM_PRESS) {
    return WM_UI_HANDLER_CONTINUE;
  }
  const auto *data = static_cast<const HudRegionData *>(region->regiondata);
  if (!data || !data->panel_id[0] || !BLI_rcti_isect_pt_v(&region->winrct, event->xy)) {
    return WM_UI_HANDLER_CONTINUE;
  }
  const int x = event->xy[0] - region->winrct.xmin;
  const int y = region->winrct.ymax - event->xy[1];
  /* Leave the collapse arrow and close button to the regular panel handler. */
  if (x < UI_UNIT_X || x >= region->winx - 2 * UI_UNIT_X || y >= (3 * UI_UNIT_Y) / 2) {
    return WM_UI_HANDLER_CONTINUE;
  }
  wmWindow *win = CTX_wm_window(C);
  auto *drag = MEM_new<HudDrag>(__func__, int2(event->xy), data->drag_offset);
  WM_event_add_ui_handler(C,
                          &win->runtime->modalhandlers,
                          hud_drag_modal,
                          hud_drag_free,
                          drag,
                          eWM_EventHandlerFlag(0));
  return WM_UI_HANDLER_BREAK;
}

void ED_area_type_hud_panel_translate(ARegion *region, const rcti &bounds)
{
  auto *data = static_cast<HudRegionData *>(region->regiondata);
  if (!data || !data->panel_id[0]) {
    return;
  }
  rcti &rect = region->winrct;
  data->drag_offset.x = std::clamp(
      data->drag_offset.x, bounds.xmin - rect.xmin, bounds.xmax - rect.xmax);
  data->drag_offset.y = std::clamp(
      data->drag_offset.y, bounds.ymin - rect.ymin, bounds.ymax - rect.ymax);
  BLI_rcti_translate(&rect, data->drag_offset.x, data->drag_offset.y);
}

static void hud_region_init(wmWindowManager *wm, ARegion *region)
{
  ED_region_panels_init(wm, region);

  /* Reset zoom from panels init because we don't want zoom allowed for redo panel. */
  region->v2d.maxzoom = 1.0f;
  region->v2d.minzoom = 1.0f;

  region_handlers_add(&region->runtime->handlers);
  WM_event_remove_ui_handler(&region->runtime->handlers, hud_drag_start, nullptr, nullptr, false);
  WM_event_add_ui_handler(nullptr,
                          &region->runtime->handlers,
                          hud_drag_start,
                          nullptr,
                          nullptr,
                          eWM_EventHandlerFlag(0));
  region->flag |= RGN_FLAG_TEMP_REGIONDATA;
}

static void hud_region_free(ARegion *region)
{
  if (region->regiondata) {
    MEM_delete(static_cast<HudRegionData *>(region->regiondata));
    region->regiondata = nullptr;
  }
}

static void hud_region_layout(const bContext *C, ARegion *region)
{
  HudRegionData *hrd = static_cast<HudRegionData *>(region->regiondata);
  if (!hrd) {
    hud_region_hide(region);
    return;
  }

  ScrArea *area = CTX_wm_area(C);
  if (hrd->panel_id[0]) {
    PanelType *panel_type = static_cast<PanelType *>(BLI_findstring(
        &region->runtime->type->paneltypes, hrd->panel_id, offsetof(PanelType, idname)));
    if (!panel_type || (panel_type->poll && !panel_type->poll(C, panel_type))) {
      hrd->panel_id[0] = '\0';
      hud_region_hide(region);
      return;
    }
  }
  else if (hrd->tool_context != hud_tool_context(C) ||
           !last_redo_poll(C, hrd->regionid, hrd->region_index_hint))
  {
    hud_region_hide(region);
    return;
  }

  const int size_y = region->sizey;

  ED_region_panels_layout(C, region);

  if (region->panels.first &&
      ((area->flag & AREA_FLAG_REGION_SIZE_UPDATE) || (region->sizey != size_y)))
  {
    int winx_new = UI_SCALE_FAC * (region->sizex + 0.5f);
    int winy_new = UI_SCALE_FAC * (region->sizey + 0.5f);
    View2D *v2d = &region->v2d;

    if (region->flag & RGN_FLAG_SIZE_CLAMP_X) {
      CLAMP_MAX(winx_new, region->winx);
    }
    if (region->flag & RGN_FLAG_SIZE_CLAMP_Y) {
      CLAMP_MAX(winy_new, region->winy);
    }

    region->winx = winx_new;
    region->winy = winy_new;

    if (region->flag & RGN_FLAG_FLOAT_ALIGN_RIGHT) {
      region->winrct.xmin = region->winrct.xmax - region->winx + 1;
    }
    else {
      region->winrct.xmax = region->winrct.xmin + region->winx - 1;
    }
    if (hrd->panel_id[0] && hrd->panel_left_valid) {
      const int translate_x = hrd->panel_left - region->winrct.xmin;
      hrd->drag_offset.x += translate_x;
      region->winrct.xmin = hrd->panel_left;
      region->winrct.xmax += translate_x;
    }
    region->winrct.ymax = (region->winrct.ymin + region->winy) - 1;
    if (hrd->panel_id[0] && hrd->panel_top_valid) {
      const int translate_y = hrd->panel_top - region->winrct.ymax;
      hrd->drag_offset.y += translate_y;
      region->winrct.ymin += translate_y;
      region->winrct.ymax = hrd->panel_top;
    }

    view2d_region_reinit(v2d, V2D_COMMONVIEW_LIST, region->winx, region->winy);

    /* Weak, but needed to avoid glitches, especially with hi-dpi
     * (where resizing the view glitches often).
     * Fortunately this only happens occasionally. */
    ED_region_panels_layout(C, region);
  }

  if (hrd->panel_id[0]) {
    hrd->panel_left = region->winrct.xmin;
    hrd->panel_left_valid = true;
    hrd->panel_top = region->winrct.ymax;
    hrd->panel_top_valid = true;
  }

  /* restore view matrix */
  view2d_view_restore(C);
}

static void hud_region_draw(const bContext *C, ARegion *region)
{
  view2d_view_ortho(&region->v2d);
  wmOrtho2_region_pixelspace(region);
  GPU_clear_color(0.0f, 0.0f, 0.0f, 0.0f);

  if ((region->flag & RGN_FLAG_HIDDEN) == 0) {
    rcti reset_rect = {};
    reset_rect.xmax = region->winx;
    reset_rect.ymax = region->winy;
    draw_menu_back(nullptr, nullptr, &reset_rect);
    ED_region_panels_draw(C, region);
  }
}

static void hud_region_listener(const wmRegionListenerParams *params)
{
  ARegion *region = params->region;
  const wmNotifier *wmn = params->notifier;

  switch (wmn->category) {
    case NC_WM:
      if (wmn->data == ND_HISTORY) {
        ED_region_tag_redraw(region);
      }
      break;
    case NC_SCENE:
      if (wmn->data == ND_MODE) {
        ED_region_tag_redraw(region);
      }
      break;
  }
}

ARegionType *ED_area_type_hud(int space_type)
{
  ARegionType *art = MEM_new_zeroed<ARegionType>(__func__);
  art->regionid = RGN_TYPE_HUD;
  art->keymapflag = ED_KEYMAP_UI | ED_KEYMAP_VIEW2D;
  art->listener = hud_region_listener;
  art->message_subscribe = ED_region_generic_tools_region_message_subscribe;
  art->layout = hud_region_layout;
  art->draw = hud_region_draw;
  art->init = hud_region_init;
  art->free = hud_region_free;

  /* We need to indicate a preferred size to avoid false `RGN_FLAG_TOO_SMALL`
   * the first time the region is created. */
  art->prefsizex = AREAMINX;
  art->prefsizey = HEADERY;

  hud_panels_register(art, space_type, art->regionid);

  art->lock = REGION_DRAW_LOCK_ALL;
  return art;
}

static ARegion *hud_region_add(ScrArea *area, const bool pinned)
{
  ARegion *region = BKE_area_region_new();
  /* Keep the standard region first for the editor's Show Adjust Last Operation setting. */
  ARegion *next = pinned ? nullptr : hud_region_find(area, true);
  if (!next) {
    next = BKE_area_find_region_type(area, RGN_TYPE_WINDOW);
  }
  if (next) {
    BLI_insertlinkbefore(&area->regionbase, next, region);
  }
  else {
    BLI_addtail(&area->regionbase, region);
  }
  region->regiontype = RGN_TYPE_HUD;
  region->alignment = RGN_ALIGN_FLOAT;
  region->overlap = true;
  region->flag |= RGN_FLAG_DYNAMIC_SIZE;
  if (pinned) {
    region->flag |= RGN_FLAG_HUD_PINNED;
  }

  return region;
}

void ED_area_type_hud_clear(wmWindowManager *wm, ScrArea *area_keep)
{
  for (wmWindow &win : wm->windows) {
    bScreen *screen = WM_window_get_active_screen(&win);
    for (ScrArea &area : screen->areabase) {
      if (&area != area_keep) {
        for (ARegion &region : area.regionbase) {
          if (region.regiontype == RGN_TYPE_HUD &&
              !(region.flag & (RGN_FLAG_HUD_PINNED | RGN_FLAG_HIDDEN)))
          {
            hud_region_hide(&region);
            ED_area_tag_redraw(&area);
          }
        }
      }
    }
  }
}

static void hud_region_show(bContext *C, ScrArea *area, const char *pinned_panel_id)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  ED_area_type_hud_clear(wm, area);

  ARegionType *art = BKE_regiontype_from_id(area->type, RGN_TYPE_HUD);
  if (art == nullptr) {
    return;
  }

  const bool pinned = pinned_panel_id != nullptr;
  ARegion *region = hud_region_find(area, pinned);
  ARegion *other = hud_region_find(area, !pinned);
  if (pinned && !other) {
    other = hud_region_add(area, false);
    other->runtime->type = art;
    hud_region_hide(other);
  }
  if (pinned && other->runtime->visible) {
    const auto *previous = region ? static_cast<const HudRegionData *>(region->regiondata) : nullptr;
    const auto *redo = static_cast<const HudRegionData *>(other->regiondata);
    if (!previous || !STREQ(previous->panel_id, pinned_panel_id) || !redo ||
        redo->tool_context != hud_tool_context(C))
    {
      hud_region_hide(other);
      ED_area_tag_redraw(area);
    }
  }
  const bool other_visible = other && other->runtime->visible;
  const wmOperator *op = WM_operator_last_redo(C);
  const bool redo_align_right = op && (op->type->flag & OPTYPE_HUD_RIGHT);
  const bool align_right = pinned || (redo_align_right && !other_visible);
  if (!pinned && region && (region->flag & RGN_FLAG_HIDDEN_BY_USER) && !redo_align_right) {
    /* Respect the user's visibility setting for the standard redo panel. */
    hud_region_hide(region);
    return;
  }

  bool init = false;
  const bool was_hidden = region == nullptr || region->runtime->visible == false;
  ARegion *region_op = CTX_wm_region(C);
  if (pinned || (region_op && region_op->regiontype == RGN_TYPE_HUD)) {
    region_op = BKE_area_find_region_type(area, RGN_TYPE_WINDOW);
  }
  BLI_assert((region_op == nullptr) || (region_op->regiontype != RGN_TYPE_HUD));
  const int region_index_hint = region_op ? area_calc_region_type_index(area, region_op) : -1;
  if (!pinned_panel_id &&
      !last_redo_poll(C, region_op ? region_op->regiontype : -1, region_index_hint))
  {
    if (region) {
      ED_region_tag_redraw(region);
      hud_region_hide(region);
    }
    return;
  }

  if (region == nullptr) {
    init = true;
    region = hud_region_add(area, pinned);
    region->runtime->type = art;
  }

  if (align_right != bool(region->flag & RGN_FLAG_FLOAT_ALIGN_RIGHT)) {
    SET_FLAG_FROM_TEST(region->flag, align_right, RGN_FLAG_FLOAT_ALIGN_RIGHT);
    ED_area_tag_region_size_update(area, region);
  }
  if (pinned && other_visible && (other->flag & RGN_FLAG_FLOAT_ALIGN_RIGHT)) {
    other->flag &= ~RGN_FLAG_FLOAT_ALIGN_RIGHT;
    ED_area_tag_region_size_update(area, other);
    ED_region_tag_redraw(other);
  }
  const char *panel_id = pinned_panel_id ? pinned_panel_id :
                                           (align_right ? redo_right_panel_id : redo_panel_id);
  for (Panel &panel : region->panels) {
    if (STREQ(panel.panelname, panel_id)) {
      if (align_right || (!pinned && other_visible)) {
        panel.flag &= ~PNL_CLOSED;
      }
      /* The floating region takes its size from the last panel in the list. */
      BLI_remlink(&region->panels, &panel);
      BLI_addtail(&region->panels, &panel);
      break;
    }
  }

  /* Let 'ED_area_update_region_sizes' do the work of placing the region.
   * Otherwise we could set the 'region->winrct' & 'region->winx/winy' here. */
  if (init) {
    ED_area_tag_region_size_update(area, region);
  }
  else {
    if (region->flag & RGN_FLAG_HIDDEN) {
      /* Also forces recalculating HUD size in hud_region_layout(). */
      ED_area_tag_region_size_update(area, region);
    }
    region->flag &= ~RGN_FLAG_HIDDEN;
  }

  {
    HudRegionData *hrd = static_cast<HudRegionData *>(region->regiondata);
    if (hrd == nullptr) {
      hrd = MEM_new<HudRegionData>(__func__);
      region->regiondata = hrd;
    }
    STRNCPY_UTF8(hrd->panel_id, pinned_panel_id ? pinned_panel_id : "");
    hrd->tool_context = hud_tool_context(C);
    if (region_op) {
      hrd->regionid = region_op->regiontype;
      hrd->region_index_hint = region_index_hint;
    }
    else {
      hrd->regionid = -1;
      hrd->region_index_hint = -1;
    }
  }

  if (init || pinned_panel_id) {
    /* This is needed or 'winrct' will be invalid. */
    wmWindow *win = CTX_wm_window(C);
    ED_area_tag_region_size_update(area, region);
    ED_area_update_region_sizes(wm, win, area);
  }

  ED_region_floating_init(region);
  ED_region_tag_redraw(region);

  /* We need to update/initialize the runtime offsets. */
  ARegion *region_win = BKE_area_find_region_type(area, RGN_TYPE_WINDOW);
  if (region_win) {
    float x, y;

    view2d_scroller_size_get(&region_win->v2d, true, &x, &y);
    region->runtime->offset_x = x;
    region->runtime->offset_y = y;
  }

  /* Reset zoom level (not well supported). */
  rctf reset_rect = {};
  reset_rect.xmax = region->winx;
  reset_rect.ymax = region->winy;
  region->v2d.cur = region->v2d.tot = reset_rect;
  region->v2d.minzoom = 1.0f;
  region->v2d.maxzoom = 1.0f;

  region->runtime->visible = !(region->flag & RGN_FLAG_HIDDEN);

  /* We shouldn't need to do this every time :S */
  /* XXX, this is evil! - it also makes the menu show on first draw. :( */
  if (region->runtime->visible) {
    ARegion *region_prev = CTX_wm_region(C);
    CTX_wm_region_set(C, region);
    hud_region_layout(C, region);
    if (!pinned && other_visible) {
      for (Panel &panel : region->panels) {
        if (STREQ(panel.panelname, panel_id) && (panel.flag & PNL_CLOSED)) {
          panel.flag &= ~PNL_CLOSED;
          hud_region_layout(C, region);
          break;
        }
      }
    }
    if (was_hidden) {
      region->winx = region->v2d.winx;
      region->winy = region->v2d.winy;
      region->v2d.cur = region->v2d.tot = reset_rect;
    }
    CTX_wm_region_set(C, region_prev);
  }

  if (pinned_panel_id) {
    /* Place the panel using its final size, including when reopening an existing HUD. */
    ED_area_tag_region_size_update(area, region);
    ED_area_update_region_sizes(wm, CTX_wm_window(C), area);
  }

  region->runtime->visible = !((region->flag & RGN_FLAG_HIDDEN) ||
                               (region->flag & RGN_FLAG_TOO_SMALL));
}

void ED_area_type_hud_ensure(bContext *C, ScrArea *area)
{
  hud_region_show(C, area, nullptr);
}

void ED_area_type_hud_panel_show(bContext *C, ScrArea *area, const char *panel_id)
{
  hud_region_show(C, area, panel_id);
}

PointerRNA &ED_area_type_hud_panel_close_button(Panel &panel, const char *operator_name)
{
  Layout &layout = *panel.layout;
  Button *button = uiDefIconButO(layout.block(),
                                 ButtonType::But,
                                 operator_name,
                                 layout.operator_context(),
                                 ICON_PANEL_CLOSE,
                                 0,
                                 0,
                                 UI_UNIT_X * 0.85f,
                                 UI_UNIT_Y,
                                 TIP_("Close panel"));
  button->emboss = EmbossType::None;
  button_icon_scale_set(button, 0.75f);
  return *button_operator_ptr_ensure(button);
}

void ED_area_type_hud_panel_hide(ScrArea *area)
{
  if (ARegion *region = hud_region_find(area, true)) {
    if (auto *data = static_cast<HudRegionData *>(region->regiondata); data && data->panel_id[0]) {
      data->panel_id[0] = '\0';
      hud_region_hide(region);
      if (ARegion *redo = hud_region_find(area, false)) {
        hud_region_hide(redo);
      }
      ED_area_tag_redraw(area);
    }
  }
}

static const HudRegionData *hud_panel_data(const bContext *C, const char *panel_id)
{
  const ScrArea *area = CTX_wm_area(C);
  const ARegion *region = hud_region_find(area, true);
  const ARegion *context_region = CTX_wm_region(C);
  if (context_region && context_region->regiontype == RGN_TYPE_HUD && context_region != region) {
    return nullptr;
  }
  const auto *data = region ? static_cast<const HudRegionData *>(region->regiondata) : nullptr;
  return data && STREQ(data->panel_id, panel_id) ? data : nullptr;
}

bool ED_area_type_hud_panel_is_open(const bContext *C, const char *panel_id)
{
  return hud_panel_data(C, panel_id) != nullptr;
}

const char *ED_area_type_hud_panel_tool_id(const bContext *C,
                                           const char *panel_id,
                                           bToolRef **r_tool)
{
  if (r_tool) {
    *r_tool = nullptr;
  }
  const HudRegionData *data = hud_panel_data(C, panel_id);
  if (!data) {
    return nullptr;
  }

  if (r_tool) {
    if (WorkSpace *workspace = CTX_wm_workspace(C)) {
      const bToolKey key = {SPACE_VIEW3D, data->tool_context.mode};
      *r_tool = WM_toolsystem_ref_find(workspace, &key);
    }
  }
  return data->tool_context.idname;
}

ARegion *ED_area_type_hud_redo_region_find(const ScrArea *area, const ARegion *hud_region)
{
  BLI_assert(hud_region->regiontype == RGN_TYPE_HUD);
  HudRegionData *hrd = static_cast<HudRegionData *>(hud_region->regiondata);

  if (!hrd || hrd->regionid == -1) {
    return nullptr;
  }

  return area_find_region_by_type_and_index_hint(area, hrd->regionid, hrd->region_index_hint);
}

/** \} */

}  // namespace blender::ui
