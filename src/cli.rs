// use ratatui::{
//     backend::CrosstermBackend,
//     layout::{Alignment, Layout, Constraint, Direction},
//     style::{Color, Style},
//     text::Line,
//     widgets::{Block, Borders, Paragraph},
//     Frame, Terminal,
// };
// use std::io::{self, stdout};
// use std::collections::HashMap;
// use rhai::Dynamic;

// #[allow(dead_code)]
// pub fn run_cli() -> io::Result<()> {
//     // Setup terminal
//     let mut terminal = Terminal::new(CrosstermBackend::new(stdout()))?;

//     // Enable raw mode for terminal control
//     crossterm::terminal::enable_raw_mode()?;

//     loop {
//         // Draw the UI
//         terminal.draw(|f| ui(f))?;

//         // Handle input - exit on 'q'
//         if crossterm::event::poll(std::time::Duration::from_millis(100))? {
//             if let crossterm::event::Event::Key(key) = crossterm::event::read()? {
//                 if key.code == crossterm::event::KeyCode::Char('q') {
//                     break;
//                 }
//             }
//         }
//     }

//     // Cleanup
//     crossterm::terminal::disable_raw_mode()?;
//     Ok(())
// }

// #[allow(dead_code)]
// fn ui(f: &mut Frame) {
//     // Create a simple layout
//     let chunks = Layout::default()
//         .direction(Direction::Vertical)
//         .margin(1)
//         .constraints([
//             Constraint::Percentage(100),
//         ])
//         .split(f.size());

//     // Simple welcome message
//     let text = vec![
//         Line::from("Hello from ratatui!"),
//         Line::from(""),
//         Line::from("Press 'q' to quit"),
//     ];

//     let paragraph = Paragraph::new(text)
//         .block(Block::default().title("Simple CLI").borders(Borders::ALL))
//         .style(Style::default().fg(Color::White))
//         .alignment(Alignment::Center);

//     f.render_widget(paragraph, chunks[0]);
// }

// #[allow(dead_code)]
// pub fn run_pipeline(producer: &str, consumer: &str) -> anyhow::Result<(crate::model::PreCompiledModel, HashMap<String, Dynamic>)> {
//     // Run producer with empty inputs, capture outputs
//     let (_, outputs) = crate::script::run_script_file_with_io(producer, HashMap::new())
//         .map_err(|e| anyhow::anyhow!(e.to_string()))?;

//     // Feed outputs as inputs into consumer
//     let (model, final_out) = crate::script::run_script_file_with_io(consumer, outputs)
//         .map_err(|e| anyhow::anyhow!(e.to_string()))?;

//     Ok((model, final_out))
// }

// #[allow(dead_code)]
// pub fn run_pipeline_many(scripts: &[String]) -> anyhow::Result<(crate::model::PreCompiledModel, HashMap<String, Dynamic>)> {
//     if scripts.is_empty() {
//         return Err(anyhow::anyhow!("No scripts provided to pipeline"));
//     }

//     let mut inputs: HashMap<String, Dynamic> = HashMap::new();
//     let mut last_model: Option<crate::model::PreCompiledModel> = None;

//     for script in scripts.iter() {
//         let (model, outputs) = crate::script::run_script_file_with_io(script, inputs)
//             .map_err(|e| anyhow::anyhow!(e.to_string()))?;
//         last_model = Some(model);
//         inputs = outputs;
//     }

//     match last_model {
//         Some(m) => Ok((m, inputs)),
//         None => Err(anyhow::anyhow!("Pipeline produced no model")),
//     }
// }
