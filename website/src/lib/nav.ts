export type NavItem = { title: string; href: string };
export type NavGroup = { title: string; items: NavItem[] };

export const nav: NavGroup[] = [
  {
    title: "Getting started",
    items: [
      { title: "Introduction", href: "/docs" },
      { title: "Installation", href: "/docs/installation" },
      { title: "Quick start", href: "/docs/quick-start" },
      { title: "Connecting a vehicle", href: "/docs/connecting" },
    ],
  },
  {
    title: "Using the app",
    items: [
      { title: "Interface tour", href: "/docs/interface" },
      { title: "Flight planning", href: "/docs/flight-planning" },
      { title: "Setup & configuration", href: "/docs/setup" },
      { title: "Logs & analysis", href: "/docs/logs" },
    ],
  },
  {
    title: "GNSS-denied",
    items: [
      { title: "Overview", href: "/docs/gnss-denied" },
      { title: "Setup wizard & pre-arm", href: "/docs/gnss-denied/setup" },
      { title: "GPS degradation & fallbacks", href: "/docs/gnss-denied/fallbacks" },
    ],
  },
  {
    title: "Simulator",
    items: [{ title: "Simulator & scenarios", href: "/docs/simulator" }],
  },
  {
    title: "Reference",
    items: [
      { title: "Build from source", href: "/docs/building" },
      { title: "Troubleshooting", href: "/docs/troubleshooting" },
      { title: "FAQ", href: "/docs/faq" },
    ],
  },
];

export const flatNav: NavItem[] = nav.flatMap((g) => g.items);
