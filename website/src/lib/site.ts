export const site = {
  name: "Mission Planner RS",
  version: "0.1.0",
  repo: "https://github.com/jonathanvineet/mission_planner_rust",
  releases: "https://github.com/jonathanvineet/mission_planner_rust/releases",
  latest: "https://github.com/jonathanvineet/mission_planner_rust/releases/latest",
  description:
    "A fast, crash-resistant ground control station for ArduPilot, rebuilt in Rust, with first-class support for flying without GPS.",
};

export const edit = (path: string) => `${site.repo}/edit/main/website/src/app/docs/${path}`;
