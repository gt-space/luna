use std::{
    collections::HashMap,
    error::Error,
    io::{self, Stdout},
    net::IpAddr,
    ops::Div,
    string::String,
    time::{Duration, Instant},
    vec::Vec,
};

use common::comm::{CompositeValveState, Measurement, ValveState};
use crossterm::{
    event::{self, DisableMouseCapture, EnableMouseCapture, Event, KeyCode, KeyModifiers},
    execute,
    terminal::{disable_raw_mode, enable_raw_mode, EnterAlternateScreen, LeaveAlternateScreen},
};
use ratatui::{prelude::*, widgets::*};
use sysinfo::{CpuExt, System, SystemExt};
use tokio::time::sleep;

use crate::server::{telemetry::TelemetrySource, Shared};

const ROLLING_VOLTAGE_DECAY: f64 = 0.8;
const ROLLING_CURRENT_DECAY: f64 = 0.8;
const ROLLING_SENSOR_DECAY: f64 = 0.8;

const YJSP_YELLOW: Color = Color::from_u32(0x00FFE659);

const WHITE: Color = Color::from_u32(0x00EEEEEE);
const BLACK: Color = Color::from_u32(0);

const GREY: Color = Color::from_u32(0x00BBBBBB);
const DARK_GREY: Color = Color::from_u32(0x00444444);

const DESATURATED_GREEN: Color = Color::from_u32(0x007AFF85);
const DESATURATED_RED: Color = Color::from_u32(0x00FF5959);
const DESATURATED_BLUE: Color = Color::from_u32(0x0075A8FF);

const YJSP_STYLE: Style = Style::new().bg(Color::from_u32(0)).fg(YJSP_YELLOW);

fn get_state_style(state: ValveState) -> Style {
    match state {
        ValveState::Undetermined => YJSP_STYLE.fg(WHITE).bg(DARK_GREY).bold(),
        ValveState::Disconnected => YJSP_STYLE.fg(BLACK).bg(GREY).bold(),
        ValveState::Open => YJSP_STYLE.fg(BLACK).bg(DESATURATED_GREEN).bold(),
        ValveState::Closed => YJSP_STYLE.fg(BLACK).bg(DESATURATED_RED).bold(),
        ValveState::Fault => YJSP_STYLE.fg(BLACK).bg(DESATURATED_BLUE).bold(),
    }
}

fn get_full_row_style(state: ValveState) -> Style {
    match state {
        ValveState::Undetermined => YJSP_STYLE.fg(WHITE).bg(DARK_GREY),
        ValveState::Disconnected => YJSP_STYLE.fg(BLACK).bg(GREY),
        ValveState::Fault => YJSP_STYLE.fg(BLACK).bg(DESATURATED_RED),
        _ => YJSP_STYLE.fg(WHITE),
    }
}

fn get_valve_name_style(state: ValveState) -> Style {
    match state {
        ValveState::Undetermined => YJSP_STYLE.bg(DARK_GREY).bold(),
        ValveState::Disconnected => YJSP_STYLE.fg(BLACK).bg(GREY).bold(),
        ValveState::Fault => YJSP_STYLE.bg(DESATURATED_RED).bold(),
        _ => YJSP_STYLE.bold(),
    }
}

struct NamedValue<T: Clone> {
    name: String,
    value: T,
}

impl<T: Clone> NamedValue<T> {
    fn new(new_name: String, new_value: T) -> NamedValue<T> {
        NamedValue {
            name: new_name,
            value: new_value,
        }
    }
}

/// A fast and stable ordered vector of objects with a corresponding string key
/// stored in a hashmap.
///
/// Used in TUI to hold items grabbed from a hashmap / hashset for a constant
/// ordering when iterated through and holding historic data.
///
/// TODO: This should likely be moved to common after unit testing is made later
/// down the line.
struct StringLookupVector<T: Clone> {
    lookup: HashMap<String, usize>,
    vector: Vec<NamedValue<T>>,
}

struct StringLookupVectorIter<'a, T: Clone> {
    reference: &'a StringLookupVector<T>,
    index: usize,
}

impl<'a, T: Clone> Iterator for StringLookupVectorIter<'a, T> {
    // we will be counting with usize
    type Item = &'a NamedValue<T>;

    // next() is the only required method
    fn next(&mut self) -> Option<Self::Item> {
        // Check to see if we've finished counting or not.
        let out = if self.index < self.reference.vector.len() {
            Some(self.reference.vector.get(self.index).unwrap())
        } else {
            None
        };

        // Increment the index
        self.index += 1;

        out
    }
}

impl<T: Clone> StringLookupVector<T> {
    const DEFAULT_CAPACITY: usize = 8;

    fn len(&self) -> usize {
        self.vector.len()
    }

    /// Creates a new StringLookupVector with a specified capacity
    fn with_capacity(capacity: usize) -> StringLookupVector<T> {
        StringLookupVector {
            lookup: HashMap::<String, usize>::with_capacity(capacity),
            vector: Vec::<NamedValue<T>>::with_capacity(capacity),
        }
    }

    /// Creates a new StringLookupVector with default capacity
    fn new() -> StringLookupVector<T> {
        StringLookupVector::with_capacity(StringLookupVector::<T>::DEFAULT_CAPACITY)
    }

    /// Checks if a key is contained within the StringLookupVector
    fn contains_key(&self, key: &String) -> bool {
        self.lookup.contains_key(key)
    }

    /// Returns true if the object was added, and false if it was replaced
    fn add(&mut self, name: &String, value: T) {
        if self.contains_key(name) {
            self.vector[self.lookup[name]].value = value;
            return;
        }
        self.lookup.insert(name.clone(), self.vector.len());
        self.vector.push(NamedValue::new(name.clone(), value));
    }

    /// Sorts the backing vector by name, meaning iterating through this
    /// structure will go through alphabetical.
    fn sort_by_name(&mut self) {
        self.vector.sort_unstable_by_key(|x| x.name.to_string());
        for i in 0..self.vector.len() {
            // Key has to exist by the nature of this structure
            *self.lookup.get_mut(&self.vector[i].name).unwrap() = i;
        }
    }

    /// Gets a mutable reference to the item with the given key.
    /// Panics if the key is not valid
    fn get_mut(&mut self, key: &String) -> Option<&mut NamedValue<T>> {
        let index = self.lookup.get(key);
        match index {
            Some(x) => self.vector.get_mut(*x),
            None => None,
        }
    }

    fn iter(&self) -> StringLookupVectorIter<'_, T> {
        StringLookupVectorIter::<T> {
            reference: self,
            index: 0,
        }
    }
}

#[derive(Clone)]
struct FullValveDatapoint {
    voltage: f64,
    current: f64,
    knows_voltage: bool,
    knows_current: bool,
    rolling_voltage_average: f64,
    rolling_current_average: f64,
    state: CompositeValveState,
}

#[derive(Clone)]
struct SensorDatapoint {
    measurement: Measurement,
    rolling_average: f64,
}

#[derive(Clone, Default)]
struct SystemDatapoint {
    device_name: Option<String>,
    ip: Option<IpAddr>,
    port: Option<u16>,
    time_since_update: Option<f64>,
    update_rate: Option<f64>,
    packet_size: Option<usize>,
    ping: Option<f64>,
    cpu_usage: Option<f32>,
    mem_usage: Option<f32>,
}

struct TelemetryPaneData {
    sensors: StringLookupVector<SensorDatapoint>,
    valves: StringLookupVector<FullValveDatapoint>,
    system_data: StringLookupVector<SystemDatapoint>,
}

impl TelemetryPaneData {
    fn new() -> TelemetryPaneData {
        TelemetryPaneData {
            sensors: StringLookupVector::<SensorDatapoint>::new(),
            valves: StringLookupVector::<FullValveDatapoint>::new(),
            system_data: StringLookupVector::<SystemDatapoint>::new(),
        }
    }
}

struct TuiData {
    selected_source: TelemetrySource,
    umbilical: TelemetryPaneData,
    radio: TelemetryPaneData,
    system_data: StringLookupVector<SystemDatapoint>,
}

impl TuiData {
    fn new() -> TuiData {
        TuiData {
            selected_source: TelemetrySource::Umbilical,
            umbilical: TelemetryPaneData::new(),
            radio: TelemetryPaneData::new(),
            system_data: StringLookupVector::<SystemDatapoint>::new(),
        }
    }

    fn selected_pane(&self) -> &TelemetryPaneData {
        match self.selected_source {
            TelemetrySource::Umbilical => &self.umbilical,
            TelemetrySource::Radio => &self.radio,
        }
    }
}

/// Updates the backing tui_data instance that is used in the rendering
/// functions.
async fn update_information(tui_data: &mut TuiData, shared: &Shared, system: &mut System) {
    async fn update_source_pane(
        pane: &mut TelemetryPaneData,
        shared: &Shared,
        source: TelemetrySource,
    ) {
        let telemetry = shared.telemetry.get(source);
        let vehicle_state = telemetry.vehicle.0.lock().await.clone();
        let sensor_readings = vehicle_state.sensor_readings.iter().collect::<Vec<_>>();
        let valve_states = vehicle_state.valve_states.iter().collect::<Vec<_>>();
        let mut sort_needed = false;

        for (ref board_name, ref stats) in vehicle_state.rolling {
            if !pane.system_data.contains_key(board_name) {
                pane.system_data.add(board_name, SystemDatapoint::default());
            }

            let dp = pane
                .system_data
                .get_mut(board_name)
                .expect("existence was just checked");

            dp.value.update_rate = Some(1.0 / stats.delta_time.as_secs_f64());
            dp.value.time_since_update = Some(stats.time_since_last_update * 1000.0);
        }

        for (name, value) in valve_states {
            match pane.valves.get_mut(name) {
                Some(x) => x.value.state = value.clone(),
                None => {
                    pane.valves.add(
                        name,
                        FullValveDatapoint {
                            voltage: 0.0,
                            current: 0.0,
                            knows_voltage: false,
                            knows_current: false,
                            rolling_voltage_average: 0.0,
                            rolling_current_average: 0.0,
                            state: value.clone(),
                        },
                    );
                    sort_needed = true;
                }
            }
        }

        if sort_needed {
            pane.valves.sort_by_name();
        }

        const CURRENT_SUFFIX: &str = "_I";
        const VOLTAGE_SUFFIX: &str = "_V";
        sort_needed = false;

        for (name, reading) in sensor_readings {
            if name.len() > 2 {
                if name.ends_with(CURRENT_SUFFIX) {
                    let mut real_name = name.clone();
                    let _ = real_name.split_off(real_name.len() - 2);

                    if let Some(pair) = pane.valves.get_mut(&real_name) {
                        let valve_datapoint = &mut pair.value;
                        valve_datapoint.current = reading.value;

                        if !valve_datapoint.knows_current {
                            valve_datapoint.rolling_current_average = reading.value;
                            valve_datapoint.knows_current = true;
                        } else {
                            valve_datapoint.rolling_current_average *= ROLLING_CURRENT_DECAY;
                            valve_datapoint.rolling_current_average +=
                                (1.0 - ROLLING_CURRENT_DECAY) * reading.value;
                        }
                        continue;
                    }
                } else if name.ends_with(VOLTAGE_SUFFIX) {
                    let mut real_name = name.clone();
                    let _ = real_name.split_off(real_name.len() - 2);

                    if let Some(pair) = pane.valves.get_mut(&real_name) {
                        let valve_datapoint = &mut pair.value;
                        valve_datapoint.voltage = reading.value;

                        if !valve_datapoint.knows_voltage {
                            valve_datapoint.rolling_voltage_average = reading.value;
                            valve_datapoint.knows_voltage = true;
                        } else {
                            valve_datapoint.rolling_voltage_average *= ROLLING_VOLTAGE_DECAY;
                            valve_datapoint.rolling_voltage_average +=
                                (1.0 - ROLLING_VOLTAGE_DECAY) * reading.value;
                        }

                        continue;
                    }
                }
            }

            match pane.sensors.get_mut(name) {
                Some(x) => {
                    x.value.measurement = reading.clone();
                    x.value.rolling_average *= ROLLING_SENSOR_DECAY;
                    x.value.rolling_average += (1.0 - ROLLING_SENSOR_DECAY) * reading.value;
                }
                None => {
                    pane.sensors.add(
                        name,
                        SensorDatapoint {
                            measurement: reading.clone(),
                            rolling_average: reading.value,
                        },
                    );
                    sort_needed = true;
                }
            }
        }

        if sort_needed {
            pane.sensors.sort_by_name();
        }
    }

    async fn update_source_stats(
        name: &String,
        source: TelemetrySource,
        tui_data: &mut TuiData,
        shared: &Shared,
    ) {
        let telemetry = shared.telemetry.get(source);
        let datapoint = tui_data
            .system_data
            .get_mut(name)
            .expect("telemetry datapoint should exist");

        if let Some(last_update) = *telemetry.last_vehicle_state.0.lock().await {
            datapoint.value.time_since_update = Some(last_update.elapsed().as_secs_f64() * 1000.0);
        }

        if let Some(dur) = *telemetry.rolling_duration.0.lock().await {
            datapoint.value.update_rate = Some(1.0 / dur);
        }

        datapoint.value.packet_size = *telemetry.packet_size.0.lock().await;
    }

    // display system statistics
    system.refresh_cpu();
    system.refresh_memory();

    let hostname = system
        .host_name()
        .unwrap_or("\x1b[33mnone\x1b[0m".to_owned());

    let flightname = "flight-01".to_string();
    let umbilical_name = "umbilical telemetry".to_string();
    let radio_name = "radio telemetry".to_string();

    if !tui_data.system_data.contains_key(&flightname) {
        tui_data
            .system_data
            .add(&flightname, SystemDatapoint::default())
    }
    if !tui_data.system_data.contains_key(&umbilical_name) {
        tui_data
            .system_data
            .add(&umbilical_name, SystemDatapoint::default());
    }
    if !tui_data.system_data.contains_key(&radio_name) {
        tui_data
            .system_data
            .add(&radio_name, SystemDatapoint::default());
    }

    let flight_datapoint = tui_data
        .system_data
        .get_mut(&flightname)
        .expect("keys guarenteed to exist");

    if let Some(flight) = shared.flight.0.lock().await.as_ref() {
        flight_datapoint.value.ip = flight.get_ip().await.ok();
        flight_datapoint.value.port = flight.get_port().await.ok();
    };

    update_source_stats(
        &umbilical_name,
        TelemetrySource::Umbilical,
        tui_data,
        shared,
    )
    .await;
    update_source_stats(&radio_name, TelemetrySource::Radio, tui_data, shared).await;

    if !tui_data.system_data.contains_key(&hostname) {
        tui_data
            .system_data
            .add(&hostname, SystemDatapoint::default());
    }

    let servo_usage: &mut SystemDatapoint =
        &mut tui_data.system_data.get_mut(&hostname).unwrap().value;

    servo_usage.cpu_usage = Some(
        system
            .cpus()
            .iter()
            .fold(0.0, |util, cpu| util + cpu.cpu_usage())
            .div(system.cpus().len() as f32),
    );

    servo_usage.mem_usage =
        Some(system.used_memory() as f32 / system.total_memory() as f32 * 100.0);

    update_source_pane(&mut tui_data.umbilical, shared, TelemetrySource::Umbilical).await;
    update_source_pane(&mut tui_data.radio, shared, TelemetrySource::Radio).await;
}

/// A function called every display round that draws the ui and handles user
/// input.
///
/// This was removed from display due to certain functions returning generic
/// errors, which cause the serializer to have an aneurysm and thus not work
/// with async.
fn display_round(
    terminal: &mut Terminal<CrosstermBackend<Stdout>>,
    tui_data: &mut TuiData,
    selected_tab: &mut usize,
    tick_rate: Duration,
    last_tick: &mut Instant,
) -> bool {
    // Draw the TUI
    let _ = terminal.draw(|f| servo_ui(f, *selected_tab, tui_data));

    // Handle user input
    {
        // This is really overly drawn out, but it's manual error handling
        // handled internally to ensure that the generic "Error"
        // returned doesn't mess with async requirements.
        let poll_res = crossterm::event::poll(Duration::from_millis(0));

        if let Err(poll_err) = poll_res {
            eprintln!("Input polling failed : {poll_err}");
            return false;
        }
        if let Ok(true) = poll_res {
            let read_res = event::read();
            if let Err(read_err) = read_res {
                eprintln!("Input reading failed : {read_err}");
                return false;
            }
            // If a quit command is recieved, return false to signal to quit
            if let Event::Key(key) = read_res.unwrap() {
                /* if let KeyCode::Char('q') = key.code {
                    return false;
                }
                if let KeyCode::Char('Q') = key.code {
                    return false;
                } */
                if let KeyCode::Char('c') = key.code {
                    if key.modifiers.contains(KeyModifiers::CONTROL) {
                        return false;
                    }
                }
                if let KeyCode::Char('C') = key.code {
                    if key.modifiers.contains(KeyModifiers::CONTROL) {
                        return false;
                    }
                }
                if matches!(key.code, KeyCode::Char('t') | KeyCode::Char('T'))
                    && key.modifiers.contains(KeyModifiers::CONTROL)
                {
                    tui_data.selected_source = match tui_data.selected_source {
                        TelemetrySource::Umbilical => TelemetrySource::Radio,
                        TelemetrySource::Radio => TelemetrySource::Umbilical,
                    };
                }
            }
        }
    }

    //
    if last_tick.elapsed() >= tick_rate {
        last_tick.clone_from(&Instant::now());
    }

    // If no quit command is recieved, return false to signal to continue
    true
}

/// Attempts to restore the terminal to the pre-servo TUI state
fn restore_terminal(
    terminal: &mut Terminal<CrosstermBackend<Stdout>>,
) -> Result<(), Box<dyn Error>> {
    // restore terminal
    disable_raw_mode()?;
    execute!(
        terminal.backend_mut(),
        LeaveAlternateScreen,
        DisableMouseCapture
    )?;
    terminal.show_cursor()?;

    //if let Err(err) = res {
    //    println!("{err:?}");
    //}

    Ok(())
}

/// The async function that drives the entire TUI.
/// Returns once it is manually quit (from within display_round)
pub async fn display(shared: Shared) -> io::Result<()> {
    // setup terminal
    enable_raw_mode()?;

    let mut stdout = io::stdout();
    execute!(stdout, EnterAlternateScreen, EnableMouseCapture)?;

    let backend = CrosstermBackend::new(stdout);
    let mut terminal = Terminal::new(backend)?;

    let mut system = System::new_all();

    // create tui_data and run the TUI
    let tick_rate = Duration::from_millis(100);
    let mut tui_data: TuiData = TuiData::new();
    let mut last_tick = Instant::now();
    let mut selected_tab: usize = 0;
    loop {
        update_information(&mut tui_data, &shared, &mut system).await;
        // Draw the TUI and handle user input, return if told to.
        if !display_round(
            &mut terminal,
            &mut tui_data,
            &mut selected_tab,
            tick_rate,
            &mut last_tick,
        ) {
            break;
        }
        // Wait until next tick
        sleep(tick_rate).await;
    }

    // Attempt to restore terminal
    if let Err(error) = restore_terminal(&mut terminal) {
        return Err(io::Error::other(error.to_string()));
    }

    Ok(())
}

/// Basic overhead ui drawing function.
/// Creates the main overarching tab and then draws the selected tab in the
/// remaining space.
fn servo_ui(f: &mut Frame, selected_tab: usize, tui_data: &TuiData) {
    let chunks: std::rc::Rc<[Rect]> = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Length(3), Constraint::Fill(1)])
        .split(f.size());

    let tab_menu = Tabs::new(vec!["Home", "Unused", "Unused"])
        .block(Block::default().title("Tabs").borders(Borders::ALL))
        .style(YJSP_STYLE)
        .highlight_style(YJSP_STYLE.fg(WHITE).bold())
        .select(selected_tab)
        .divider(symbols::line::VERTICAL);

    f.render_widget(tab_menu, chunks[0]);

    match selected_tab {
        0 => home_menu(f, chunks[1], tui_data),
        _ => bad_tab(f, chunks[1]),
    };
}

/// Tab render function used when the selected tab is invalid
fn bad_tab(_: &mut Frame, _: Rect) {}

/// Home tab render function displaying
/// System, Valves, and Sensor Information
fn home_menu(f: &mut Frame, area: Rect, tui_data: &TuiData) {
    let selected_source_label = match tui_data.selected_source {
        TelemetrySource::Umbilical => "Umbilical",
        TelemetrySource::Radio => "Radio",
    };
    let horizontal = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([
            Constraint::Fill(1),
            Constraint::Length(40),
            Constraint::Length(75),
            Constraint::Length(45),
            Constraint::Fill(1),
        ])
        .split(area);

    // Filler for right side of screen to center actual data
    draw_empty(f, horizontal[0]);

    // System Info Column
    draw_system_info(f, horizontal[1], tui_data);

    // Valve Data Column
    draw_valves(
        f,
        horizontal[2],
        tui_data.selected_pane(),
        selected_source_label,
    );

    // Sensor Data Column
    draw_sensors(
        f,
        horizontal[3],
        tui_data.selected_pane(),
        selected_source_label,
    );

    // Filler for left side of screen to center actual data
    draw_empty(f, horizontal[4]);
}

/// Draws an empty table within an area. Used to fill a region with the
/// YJSP_STYLE's background.
fn draw_empty(f: &mut Frame, area: Rect) {
    let widths = [Constraint::Fill(1)];

    let empty_table: Table<'_> = Table::new(Vec::<Row>::new(), widths)
        .style(YJSP_STYLE)
        .header(Row::new(vec![Span::from("").into_centered_line()]).style(Style::new().bold()));

    f.render_widget(empty_table, area);
}

/// Draws system info as listed in tui_data.system_data
/// See update_information for how this data is gathered
fn draw_system_info(f: &mut Frame, area: Rect, tui_data: &TuiData) {
    let all_systems: &StringLookupVector<SystemDatapoint> = &tui_data.system_data;
    let source_systems: &StringLookupVector<SystemDatapoint> =
        &tui_data.selected_pane().system_data;

    // Styles used in table
    let name_style = YJSP_STYLE.bold();
    let data_style = YJSP_STYLE.fg(WHITE);
    let error_style = YJSP_STYLE.fg(DESATURATED_RED);

    // Make rows
    let mut rows: Vec<Row> =
        Vec::<Row>::with_capacity((all_systems.len() + source_systems.len()) * 3);

    for name_datapoint_pair in all_systems.iter() {
        let name: &String = &name_datapoint_pair.name;
        let datapoint: &SystemDatapoint = &name_datapoint_pair.value;

        // Name of system
        rows.push(
            Row::new(vec![
                Cell::from(Span::from(name.clone()).into_centered_line()),
                Cell::from(Span::from("")),
                Cell::from(Span::from("")),
            ])
            .style(name_style),
        );

        //  CPU Usage

        if let Some(cpu_usage) = datapoint.cpu_usage {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("CPU Usage").into_right_aligned_line()),
                    Cell::from(Span::from(format!("{:.1}", cpu_usage)).into_right_aligned_line()),
                    Cell::from(Span::from("%")),
                ])
                .style(data_style),
            );
        }

        //  Memory Usage

        if let Some(mem_usage) = datapoint.mem_usage {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Memory Usage").into_right_aligned_line()),
                    Cell::from(Span::from(format!("{:.1}", mem_usage)).into_right_aligned_line()),
                    Cell::from(Span::from("%")),
                ])
                .style(data_style),
            );
        }

        //  Device Name

        if let Some(device_name) = &datapoint.device_name {
            let handle_name = device_name.to_string();
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Device Name").into_right_aligned_line()),
                    Cell::from(Span::from(handle_name.clone()).into_right_aligned_line()),
                    Cell::from(Span::from("")),
                ])
                .style(data_style),
            );
        }

        //  Time since last request

        if let Some(time_since_update) = &datapoint.time_since_update {
            let handle_last_update = format!("{:.3}", time_since_update);

            let last_update_val = datapoint.time_since_update;

            let last_request_style = if last_update_val > Some(1000.0) {
                error_style
            } else {
                data_style
            };

            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Last Update").into_right_aligned_line())
                        .style(data_style),
                    Cell::from(Span::from(handle_last_update.clone()).into_right_aligned_line()),
                    Cell::from(Span::from("ms")),
                ])
                .style(last_request_style),
            );
        }

        //  Update Rate
        if let Some(update_rate) = &datapoint.update_rate {
            let handle_update_rate = format!("{:.3}", update_rate);

            let update_rate_val = datapoint.update_rate;

            let update_rate_style = if update_rate_val <= Some(50.0) {
                error_style
            } else {
                data_style
            };

            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Update Rate").into_right_aligned_line()),
                    Cell::from(Span::from(handle_update_rate).into_right_aligned_line()),
                    Cell::from(Span::from("Hz")),
                ])
                .style(update_rate_style),
            );
        }

        if let Some(packet_size) = datapoint.packet_size {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Packet Size").into_right_aligned_line()),
                    Cell::from(Span::from(packet_size.to_string()).into_right_aligned_line()),
                    Cell::from(Span::from("B")),
                ])
                .style(data_style),
            );
        }

        //  Ping

        if let Some(ping) = &datapoint.ping {
            let handle_ping = ping.to_string();
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Ping").into_right_aligned_line()),
                    Cell::from(Span::from(handle_ping.clone()).into_right_aligned_line()),
                    Cell::from(Span::from("ms")),
                ])
                .style(data_style),
            );
        }

        //  IP
        if let Some(ip) = &datapoint.ip {
            let handle_ip = ip.to_string();

            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("IP").into_right_aligned_line()),
                    Cell::from(
                        Span::from(handle_ip.clone())
                            .into_right_aligned_line()
                            .style(Style::default()),
                    ),
                    Cell::from(Span::from("")),
                ])
                .style(data_style),
            );
        }

        //  Port
        if let Some(port) = &datapoint.port {
            let handle_port = port.to_string();

            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Port").into_right_aligned_line()),
                    Cell::from(
                        Span::from(handle_port.clone())
                            .into_right_aligned_line()
                            .style(Style::default()),
                    ),
                    Cell::from(Span::from("")),
                ])
                .style(data_style),
            );
        }
    }

    for name_datapoint_pair in source_systems.iter() {
        let name: &String = &name_datapoint_pair.name;
        let datapoint: &SystemDatapoint = &name_datapoint_pair.value;

        rows.push(
            Row::new(vec![
                Cell::from(Span::from(name.clone()).into_centered_line()),
                Cell::from(Span::from("")),
                Cell::from(Span::from("")),
            ])
            .style(name_style),
        );

        if let Some(time_since_update) = &datapoint.time_since_update {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Last Update").into_right_aligned_line()),
                    Cell::from(
                        Span::from(format!("{:.3}", time_since_update)).into_right_aligned_line(),
                    ),
                    Cell::from(Span::from("ms")),
                ])
                .style(data_style),
            );
        }

        if let Some(update_rate) = &datapoint.update_rate {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Update Rate").into_right_aligned_line()),
                    Cell::from(Span::from(format!("{:.3}", update_rate)).into_right_aligned_line()),
                    Cell::from(Span::from("Hz")),
                ])
                .style(data_style),
            );
        }

        if let Some(packet_size) = datapoint.packet_size {
            rows.push(
                Row::new(vec![
                    Cell::from(Span::from("Packet Size").into_right_aligned_line()),
                    Cell::from(Span::from(packet_size.to_string()).into_right_aligned_line()),
                    Cell::from(Span::from("B")),
                ])
                .style(data_style),
            );
        }
    }

    //  ~Fixed size widths that can scale to a smaller window
    let widths = [Constraint::Max(20), Constraint::Max(12), Constraint::Max(2)];

    //  Make the table itself
    let sensor_table: Table<'_> = Table::new(rows, widths)
        .style(name_style)
        // It has an optional header, which is simply a Row always visible at the
        // top.
        .header(
            Row::new(vec![
                Span::from("Name").into_centered_line(),
                Span::from("Value").into_centered_line(),
                Line::from(""),
            ])
            .style(Style::new().bold())
            // To add space between the header and the rest of the rows, specify the
            // margin
            .bottom_margin(1),
        )
        // As any other widget, a Table can be wrapped in a Block.
        .block(
            Block::default()
                .title("Systems (Ctrl+T toggles data source)")
                .borders(Borders::ALL),
        )
        // The selected row and its content can also be styled.
        .highlight_style(Style::new().reversed())
        // ...and potentially show a symbol in front of the selection.
        .highlight_symbol(">>");

    f.render_widget(sensor_table, area);
}

/// Draws valve states as listed in tui_data.valves
/// See update_information for how this data is gathered
fn draw_valves(f: &mut Frame, area: Rect, pane: &TelemetryPaneData, selected_source_label: &str) {
    //  Get valve states from TUI
    let full_valves: &StringLookupVector<FullValveDatapoint> = &pane.valves;

    // Make rows
    let mut rows: Vec<Row> = Vec::<Row>::with_capacity(full_valves.len());
    for pair in full_valves.iter() {
        let name = &pair.name;
        let datapoint = &pair.value;

        // Get base style used in this row based on the actual (derived) state
        // of the valve
        let normal_style = get_full_row_style(datapoint.state.actual);
        let name_style = get_valve_name_style(datapoint.state.actual);

        // Determine rolling change of voltage and current via value - rolling
        // average of value as calculated by update_information. And color code
        // the change based on it's magnitude and sign (increasing /
        // decreasing). Color coding is based on fixed thresholds set
        // for voltage and current independently.
        let d_v = datapoint.voltage - datapoint.rolling_voltage_average;
        let d_v_style: Style = if d_v.abs() < 0.1 {
            normal_style
        } else if d_v > 0.0 {
            normal_style.fg(Color::Green)
        } else {
            normal_style.fg(Color::Red)
        };

        let d_i: f64 = datapoint.current - datapoint.rolling_current_average;
        let d_i_style: Style = if d_i.abs() < 0.025 {
            normal_style
        } else if d_i > 0.0 {
            normal_style.fg(Color::Green)
        } else {
            normal_style.fg(Color::Red)
        };

        let voltage_rows = if datapoint.knows_voltage {
            [
                Cell::from(
                    Span::from(format!("{:.2}", datapoint.voltage)).into_right_aligned_line(),
                ), // Voltage
                Cell::from(Span::from(format!("{:+.3}", d_v)).into_right_aligned_line())
                    .style(d_v_style),
            ]
        } else {
            [Cell::from(""), Cell::from("")]
        };

        let current_rows = if datapoint.knows_current {
            [
                Cell::from(
                    Span::from(format!("{:.3}", datapoint.current)).into_right_aligned_line(),
                ), // Current
                Cell::from(Span::from(format!("{:+.3}", d_i)).into_right_aligned_line())
                    .style(d_i_style), // Rolling change of current
            ]
        } else {
            [Cell::from(""), Cell::from("")]
        };

        // Make the actual row of info
        rows.push(
            Row::new(vec![
                Cell::from(
                    Span::from(name.clone())
                        .into_centered_line()
                        .style(name_style),
                ), // Name of Valve
                voltage_rows[0].clone(),
                voltage_rows[1].clone(),
                current_rows[0].clone(),
                current_rows[1].clone(),
                // Actual / Derived state of valve
                Cell::from(Span::from(format!("{}", datapoint.state.actual)).into_centered_line())
                    .style(get_state_style(datapoint.state.actual)),
                // Commanded state of valve
                Cell::from(
                    Span::from(format!("{}", datapoint.state.commanded)).into_centered_line(),
                )
                .style(get_state_style(datapoint.state.commanded)),
            ])
            .style(normal_style),
        );
    }

    let widths = [
        Constraint::Length(12),
        Constraint::Length(7),
        Constraint::Length(8),
        Constraint::Length(8),
        Constraint::Length(9),
        Constraint::Length(12),
        Constraint::Length(12),
    ];

    let valve_table: Table<'_> = Table::new(rows, widths)
        .style(YJSP_STYLE)
        // It has an optional header, which is simply a Row always visible at
        // the top.
        .header(
            Row::new(vec![
                Span::from("Name").into_centered_line(),
                Span::from("Voltage").into_right_aligned_line(),
                Line::from(""),
                Span::from("Current").into_right_aligned_line(),
                Line::from(""),
                Span::from("Derived").into_centered_line(),
                Span::from("Commanded").into_centered_line(),
            ])
            .style(Style::new().bold())
            // To add space between the header and the rest of the rows, specify the
            // margin
            .bottom_margin(1),
        )
        // As any other widget, a Table can be wrapped in a Block.
        .block(
            Block::default()
                .title(format!("Valves ({selected_source_label})"))
                .borders(Borders::ALL),
        )
        // The selected row and its content can also be styled.
        .highlight_style(Style::new().reversed())
        // ...and potentially show a symbol in front of the selection.
        .highlight_symbol(">>");

    f.render_widget(valve_table, area);
}

/// Draws sensors as listed in tui_data.sensors
/// See update_information for how this data is gathered
fn draw_sensors(f: &mut Frame, area: Rect, pane: &TelemetryPaneData, selected_source_label: &str) {
    //  Get sensor measurements from TUI
    let full_sensors: &StringLookupVector<SensorDatapoint> = &pane.sensors;

    //  Styles used in table
    let normal_style = YJSP_STYLE;
    let data_style = normal_style.fg(WHITE);

    //  Make rows
    let mut rows: Vec<Row> = Vec::<Row>::with_capacity(full_sensors.len());

    for name_datapoint_pair in full_sensors.iter() {
        let name: &String = &name_datapoint_pair.name;
        let datapoint: &SensorDatapoint = &name_datapoint_pair.value;

        // Determine rolling change of the measurement value via value - rolling
        // average of value as calculated by update_information
        // And color code the change based on it's magnitude and sign
        // (increasing / decreasing)
        let d_v = datapoint.measurement.value - datapoint.rolling_average;

        // As values can have vastly differing units, the color code change is
        // 1% of the value, with a minimum change threshold of 0.01 if
        // the value is less than 1
        let value_magnitude_min: f64 = 1.0;
        let value_magnitude = datapoint.rolling_average.abs().max(value_magnitude_min);

        // If the change is > 1% the rolling averages value, then it's
        // considered significant enough to highlight. Since sensors
        // have a bigger potential range, a flat delta threshold is a
        // bad idea as it would require configuration.
        let d_v_style: Style = if d_v.abs() / value_magnitude < 0.01 {
            data_style
        } else if d_v > 0.0 {
            normal_style.fg(Color::Green)
        } else {
            normal_style.fg(Color::Red)
        };

        rows.push(
            Row::new(vec![
                Cell::from(
                    Span::from(name.clone())
                        .style(normal_style)
                        .bold()
                        .into_right_aligned_line(),
                ), // Sensor Name
                Cell::from(
                    Span::from(format!("{:.3}", datapoint.measurement.value))
                        .into_right_aligned_line()
                        .style(data_style),
                ), // Measurement value
                Cell::from(
                    Span::from(format!("{}", datapoint.measurement.unit))
                        .into_left_aligned_line()
                        .style(data_style.fg(GREY)),
                ), // Measurement unit
                Cell::from(Span::from(format!("{:+.3}", d_v)).into_left_aligned_line())
                    .style(d_v_style), /* Rolling Change of value (see
                                        * update_information) */
            ])
            .style(normal_style),
        );
    }

    //  ~Fixed Lengths with some room to expand
    let widths = [
        Constraint::Min(12),
        Constraint::Min(10),
        Constraint::Length(5),
        Constraint::Min(14),
    ];

    //  Make the table itself
    let sensor_table: Table<'_> = Table::new(rows, widths)
        .style(normal_style)
        // It has an optional header, which is simply a Row always visible at the
        // top.
        .header(
            Row::new(vec![
                Span::from("Name").into_right_aligned_line(),
                Span::from("Value").into_right_aligned_line(),
                Span::from("Unit").into_centered_line(),
                Span::from("Rolling Change").into_centered_line(),
            ])
            .style(Style::new().bold())
            // To add space between the header and the rest of the rows, specify the
            // margin
            .bottom_margin(1),
        )
        // As any other widget, a Table can be wrapped in a Block.
        .block(
            Block::default()
                .title(format!("Sensors ({selected_source_label})"))
                .borders(Borders::ALL),
        )
        // The selected row and its content can also be styled.
        .highlight_style(Style::new().reversed())
        // ...and potentially show a symbol in front of the selection.
        .highlight_symbol(">>");

    //  Render
    f.render_widget(sensor_table, area);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server;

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
        assert_eq!(
            names,
            vec!["a".to_string(), "b".to_string(), "c".to_string()]
        );
    }

    #[test]
    fn string_lookup_vector_iter_yields_all_items() {
        let mut v: StringLookupVector<i32> = StringLookupVector::new();
        v.add(&"x".to_string(), 10);
        v.add(&"y".to_string(), 20);

        let collected: Vec<(String, i32)> =
            v.iter().map(|nv| (nv.name.clone(), nv.value)).collect();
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
        matches!(
            tui.selected_source,
            server::telemetry::TelemetrySource::Umbilical
        );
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
