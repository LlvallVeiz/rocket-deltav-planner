//! Binary entry point: all behaviour lives in the library CLI.

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    std::process::exit(rocket_deltav_planner::cli::run(args));
}
