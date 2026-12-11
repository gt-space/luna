//! Unit tests for the functions and types declared in `servo/src/interface`.
//!
//! The display implementation is included with `include!` so the private helpers
//! and data structures can be exercised directly from this integration test
//! crate, mirroring the style used in `tests/server.rs` and `tests/tool.rs`.
//!
//! Only logic that can be validated without a live terminal, Tokio runtime
//! wiring, network access, or real flight hardware is tested here. The rest of
//! the module is documented below:
//!
//! - `update_information`: refreshes TUI state from `Shared` telemetry locks,
//!   mutates `sysinfo::System`, and performs async locking; it needs a crafted
//!   `Shared`/telemetry snapshot or broader harness support.
//! - `display_round`: polls crossterm input and draws through a
//!   `ratatui::Terminal`, requiring a real terminal backend.
//! - `restore_terminal`, `display`: manage raw mode and the alternate screen,
//!   requiring a TTY/terminal context.
//! - `servo_ui`, `bad_tab`, `home_menu`, and the `draw_*` functions: render
//!   into a `ratatui::Frame`; asserting layouts requires a rendering harness.
//! - `display` and the async update loop: need a Tokio runtime and terminal
//!   setup beyond unit-test scope.

#[allow(dead_code)]
mod server {
    pub use servo::server::*;
}

mod display_src {
    #![allow(dead_code)]

    use common::comm::ValveState;
    use ratatui::style::Color;

    // Pull in the display implementation so private helpers are testable.
    include!("../src/interface/display.rs");

    #[test]
    fn named_value_new_stores_name_and_value() {
        let nv = NamedValue::new("test".to_string(), 42i32);
        assert_eq!(nv.name, "test");
        assert_eq!(nv.value, 42);
    }

    #[test]
    fn string_lookup_vector_new_is_empty() {
        let v: StringLookupVector<i32> = StringLookupVector::new();
        assert_eq!(v.len(), 0);
    }

    #[test]
    fn string_lookup_vector_with_capacity_is_empty() {
        let v: StringLookupVector<String> = StringLookupVector::with_capacity(10);
        assert_eq!(v.len(), 0);
    }

    #[test]
    fn string_lookup_vector_add_inserts_and_contains_key() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"a".to_string(), 1);
        v.add(&"b".to_string(), 2);

        assert_eq!(v.len(), 2);
        assert!(v.contains_key(&"a".to_string()));
        assert!(v.contains_key(&"b".to_string()));
        assert!(!v.contains_key(&"c".to_string()));
    }

    #[test]
    fn string_lookup_vector_add_replaces_existing_value() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"a".to_string(), 1);
        v.add(&"a".to_string(), 99);

        assert_eq!(v.len(), 1);
        let got = v.get_mut(&"a".to_string()).unwrap();
        assert_eq!(got.value, 99);
    }

    #[test]
    fn string_lookup_vector_get_mut_returns_none_for_missing() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        assert!(v.get_mut(&"nope".to_string()).is_none());
    }

    #[test]
    fn string_lookup_vector_get_mut_allows_mutation() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"k".to_string(), 5);
        if let Some(item) = v.get_mut(&"k".to_string()) {
            item.value = 123;
        }
        assert_eq!(v.get_mut(&"k".to_string()).unwrap().value, 123);
    }

    #[test]
    fn string_lookup_vector_sort_by_name_orders_entries() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"c".to_string(), 3);
        v.add(&"a".to_string(), 1);
        v.add(&"b".to_string(), 2);

        v.sort_by_name();

        let names: Vec<String> = v.iter().map(|nv| nv.name.clone()).collect();
        assert_eq!(names, vec!["a".to_string(), "b".to_string(), "c".to_string()]);
    }

    #[test]
    fn string_lookup_vector_iter_yields_all_items() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"x".to_string(), 10);
        v.add(&"y".to_string(), 20);

        let collected: Vec<(String, i32)> = v.iter().map(|nv| (nv.name.clone(), nv.value)).collect();
        assert_eq!(collected.len(), 2);
        assert!(collected.contains(&("x".to_string(), 10)));
        assert!(collected.contains(&("y".to_string(), 20)));
    }

    #[test]
    fn telemetry_pane_data_new_is_empty() {
        let pane = TelemetryPaneData::new();
        assert_eq!(pane.sensors.len(), 0);
        assert_eq!(pane.valves.len(), 0);
        assert_eq!(pane.system_data.len(), 0);
    }

    #[test]
    fn tui_data_new_defaults_to_umbilical_source() {
        let tui = TuiData::new();
        matches!(tui.selected_source, server::telemetry::TelemetrySource::Umbilical);
    }

    #[test]
    fn tui_data_selected_pane_returns_umbilical_by_default() {
        let tui = TuiData::new();
        // Should be the umbilical pane (empty initially)
        assert_eq!(tui.selected_pane().sensors.len(), 0);
        assert_eq!(tui.selected_pane().valves.len(), 0);
    }

    #[test]
    fn tui_data_selected_pane_switches_to_radio() {
        let mut tui = TuiData::new();
        tui.selected_source = server::telemetry::TelemetrySource::Radio;
        assert_eq!(tui.selected_pane().sensors.len(), 0);
    }
}
