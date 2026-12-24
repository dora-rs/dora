use super::Executable;
use dora_core::descriptor::{Descriptor, DescriptorExt};
use eyre::Context;
use std::{
    fs::File,
    io::Write,
    path::{Path, PathBuf},
};

const MERMAID_TEMPLATE: &str = include_str!("graph/mermaid-template.html");

#[derive(Debug, clap::Args)]
/// Generate a visualization of the given graph using mermaid.js. Use --open to open browser.
pub struct Graph {
    /// Path to the dataflow descriptor file
    #[clap(value_name = "PATH", value_hint = clap::ValueHint::FilePath)]
    dataflow: PathBuf,
    /// Visualize the dataflow as a Mermaid diagram (instead of HTML)
    #[clap(long, action)]
    mermaid: bool,
    /// Open the HTML visualization in the browser
    #[clap(long, action)]
    open: bool,
}

impl Executable for Graph {
    fn execute(self) -> eyre::Result<()> {
        create(self.dataflow, self.mermaid, self.open)
    }
}

fn create(dataflow: std::path::PathBuf, mermaid: bool, open: bool) -> eyre::Result<()> {
    if mermaid {
        let visualized = visualize_as_mermaid(&dataflow)?;
        write_mermaid(&visualized, &mut std::io::stdout(), &mut std::io::stderr())?;
    } else {
        let html = visualize_as_html(&dataflow)?;

        let working_dir = std::env::current_dir().wrap_err("failed to get current working dir")?;
        let graph_filename = match dataflow.file_stem().and_then(|n| n.to_str()) {
            Some(name) => format!("{name}-graph"),
            None => "graph".into(),
        };
        let mut extra = 0;
        let path = loop {
            let adjusted_file_name = if extra == 0 {
                format!("{graph_filename}.html")
            } else {
                format!("{graph_filename}.{extra}.html")
            };
            let path = working_dir.join(&adjusted_file_name);
            if path.exists() {
                extra += 1;
            } else {
                break path;
            }
        };

        let mut file = File::create(&path).context("failed to create graph HTML file")?;
        file.write_all(html.as_bytes())?;

        println!(
            "View graph by opening the following in your browser:\n  {}",
            file_url(&path)
        );

        if open {
            webbrowser::open(
                path.as_os_str()
                    .to_str()
                    .ok_or_else(|| eyre::eyre!("path contains non-UTF-8 characters"))?,
            )?;
        }
    }
    Ok(())
}

/// Writes only the diagram to `out`, so that it can be redirected to a file or
/// piped into another tool. The usage hint goes to `hint_out`.
fn write_mermaid(
    visualized: &str,
    out: &mut impl Write,
    hint_out: &mut impl Write,
) -> eyre::Result<()> {
    writeln!(out, "{visualized}").context("failed to write Mermaid diagram")?;
    writeln!(
        hint_out,
        "Paste the above output on https://mermaid.live/ or in a \
        ```mermaid code block on GitHub to display it."
    )
    .context("failed to write usage hint")?;
    Ok(())
}

/// A `file://` URL for an absolute `path`. Pasting the path behind `file://`
/// breaks on Windows (`file://C:\...`) and on a path with `#`, `?`, `%` or a
/// space in it, which a browser reads as part of the URL syntax.
fn file_url(path: &Path) -> String {
    url::Url::from_file_path(path)
        .map(String::from)
        .unwrap_or_else(|()| format!("file://{}", path.display()))
}

pub fn visualize_as_html(dataflow: &Path) -> eyre::Result<String> {
    let mermaid = visualize_as_mermaid(dataflow)?;
    Ok(MERMAID_TEMPLATE.replacen("____insert____", &mermaid, 1))
}

pub fn visualize_as_mermaid(dataflow: &Path) -> eyre::Result<String> {
    let working_dir = dataflow
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| std::path::Path::new("."));
    let raw = Descriptor::blocking_read(dataflow)
        .with_context(|| format!("failed to read dataflow at `{}`", dataflow.display()))?;
    let (descriptor, boundaries) = raw
        .expand_with_boundaries(working_dir)
        .context("failed to expand modules")?;
    let visualized = descriptor
        .visualize_as_mermaid_with_boundaries(&boundaries)
        .context("failed to visualize descriptor")?;

    Ok(visualized)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mermaid_output_contains_only_the_diagram() {
        let diagram = "flowchart TB\n  a -- out --> b";
        let (mut out, mut hint) = (Vec::new(), Vec::new());

        write_mermaid(diagram, &mut out, &mut hint).unwrap();

        assert_eq!(String::from_utf8(out).unwrap(), format!("{diagram}\n"));
        assert!(String::from_utf8(hint).unwrap().contains("mermaid.live"));
    }

    #[test]
    fn file_url_points_at_the_file() {
        let path = std::env::temp_dir().join("proj #1?").join("my graph.html");
        let url = url::Url::parse(&file_url(&path)).expect("a valid URL");
        assert_eq!(url.scheme(), "file");
        assert_eq!(url.fragment(), None);
        assert_eq!(url.query(), None);
        assert_eq!(url.to_file_path(), Ok(path));
    }
}
