import Image from "next/image";
import Link from "next/link";
import { GitHubIcon } from "@/components/site-header";
import { site } from "@/lib/site";

const features = [
  {
    title: "Fly",
    body: "HUD, moving map, mode control, Guided fly-to-here, gauges, servo and relay control, telemetry recording and replay.",
    href: "/docs/interface",
  },
  {
    title: "Plan",
    body: "Click-to-plan missions with every MAV_CMD, geofences, rally points, survey grids and SRTM terrain checks.",
    href: "/docs/flight-planning",
  },
  {
    title: "Set up",
    body: "Firmware install, accel/compass/radio/ESC calibration, frame and motor test, failsafes and a full parameter editor.",
    href: "/docs/setup",
  },
  {
    title: "Analyse",
    body: "DataFlash and tlog parsing, field plotting, log download from the vehicle and automatic LogAnalyzer checks.",
    href: "/docs/logs",
  },
  {
    title: "Simulate",
    body: "Built-in MAVLink simulator for copter, plane, rover and sub, with GPS-jamming, spoofing and VIO-loss scenarios.",
    href: "/docs/simulator",
  },
  {
    title: "Connect",
    body: "Serial with auto-baud, UDP and TCP in both directions, several vehicles per link, SiK radios and DroneCAN.",
    href: "/docs/connecting",
  },
];

const gnss = [
  ["Navigation source panel", "Switch EKF3 source sets with MAV_CMD_SET_EKF_SOURCE_SET and see what each one does."],
  ["Estimator health", "Variances, innovations, VIO quality, latency and drift, graded with plain-language reasons."],
  ["Setup wizard", "Catches NED/ENU swaps, flipped Z and yaw offsets, and proposes the exact parameter fix."],
  ["Pre-arm checklist", "Odometry rate, map initialised, EKF on ExtNav, origin set and a guided move-by-hand test."],
  ["Local-frame planner", "Click goals on a SLAM map or floor plan, add no-go zones, and fly them in Guided mode."],
  ["Degradation fallbacks", "Detects jamming and spoofing, then holds, lands, retraces or switches source automatically."],
];

const platforms = [
  { name: "macOS", detail: "11+ · Universal (Apple Silicon & Intel)", file: ".dmg" },
  { name: "Windows", detail: "10 / 11 · x86_64", file: "Installer or portable .zip" },
  { name: "Linux", detail: "Ubuntu 22.04+ · Debian 12+", file: ".deb or AppImage" },
];

export default function Home() {
  return (
    <main className="flex-1">
      {/* Hero */}
      <section className="relative overflow-hidden border-b border-line">
        <div
          aria-hidden
          className="pointer-events-none absolute inset-0 opacity-[0.07] [background-image:linear-gradient(var(--color-line-strong)_1px,transparent_1px),linear-gradient(90deg,var(--color-line-strong)_1px,transparent_1px)] [background-size:48px_48px]"
        />
        <div className="relative mx-auto grid max-w-7xl gap-12 px-5 py-20 lg:grid-cols-[1.1fr_0.9fr] lg:items-center lg:py-28">
          <div>
            <p className="mb-5 inline-flex items-center gap-2 rounded-full border border-line bg-panel px-3 py-1 text-xs text-muted">
              <span className="h-1.5 w-1.5 rounded-full bg-amber" />
              Pre-release · v{site.version}
            </p>
            <h1 className="text-4xl font-semibold leading-[1.08] tracking-tight text-text sm:text-5xl lg:text-6xl">
              Ground control for ArduPilot,
              <br />
              <span className="text-green-soft">built in Rust.</span>
            </h1>
            <p className="mt-6 max-w-xl text-lg leading-relaxed text-muted">
              A native rebuild of Mission Planner for Windows, macOS and Linux. It&apos;s fast, hard to crash, and has
              first-class tools for flying without GPS.
            </p>
            <div className="mt-9 flex flex-wrap gap-3">
              <Link
                href="/docs/installation"
                className="rounded-lg bg-green px-5 py-2.5 font-medium text-ink transition-colors hover:bg-green-soft"
              >
                Download
              </Link>
              <Link
                href="/docs/quick-start"
                className="rounded-lg border border-line-strong px-5 py-2.5 font-medium text-text transition-colors hover:bg-raised"
              >
                Quick start
              </Link>
              <a
                href={site.repo}
                className="flex items-center gap-2 rounded-lg px-4 py-2.5 font-medium text-muted transition-colors hover:text-text"
              >
                <GitHubIcon /> Source
              </a>
            </div>
          </div>

          <div className="relative mx-auto w-full max-w-md">
            <div className="rounded-2xl border border-line bg-panel p-6 shadow-2xl shadow-black/40">
              <div className="flex items-center gap-4">
                <Image src="/icon-256.png" alt="Mission Planner RS icon" width={64} height={64} className="rounded-xl" priority />
                <div>
                  <p className="font-semibold text-text">{site.name}</p>
                  <p className="text-sm text-muted">GPL-3.0 · open source</p>
                </div>
              </div>
              <pre className="mt-6 overflow-x-auto rounded-lg border border-line bg-ink p-4 font-mono text-[13px] leading-relaxed text-[#cfd9de]">
                <span className="text-faint"># try it without a drone</span>
                {"\n"}
                <span className="text-green-soft">$</span> missionplanner-rs --demo
                {"\n\n"}
                <span className="text-faint"># or rehearse a GPS jam</span>
                {"\n"}
                <span className="text-green-soft">$</span> mp-sim --scenario \{"\n"}    gps-jam-mid-mission
              </pre>
              <dl className="mt-6 grid grid-cols-3 gap-3 text-center">
                {[
                  ["9", "crates"],
                  ["3", "platforms"],
                  ["0", "panics allowed"],
                ].map(([n, l]) => (
                  <div key={l} className="rounded-lg border border-line bg-raised/50 py-3">
                    <dt className="font-mono text-xl font-semibold text-text">{n}</dt>
                    <dd className="mt-0.5 text-xs text-muted">{l}</dd>
                  </div>
                ))}
              </dl>
            </div>
          </div>
        </div>
      </section>

      {/* Features */}
      <section className="mx-auto max-w-7xl px-5 py-20">
        <h2 className="text-2xl font-semibold tracking-tight text-text sm:text-3xl">Everything a GCS needs</h2>
        <p className="mt-3 max-w-2xl text-muted">
          The full Mission Planner workflow, from first firmware flash to post-flight log review.
        </p>
        <div className="mt-10 grid gap-px overflow-hidden rounded-xl border border-line bg-line sm:grid-cols-2 lg:grid-cols-3">
          {features.map((f) => (
            <Link key={f.title} href={f.href} className="group bg-ink p-6 transition-colors hover:bg-panel">
              <h3 className="font-semibold text-text group-hover:text-green-soft">{f.title}</h3>
              <p className="mt-2 text-sm leading-relaxed text-muted">{f.body}</p>
            </Link>
          ))}
        </div>
      </section>

      {/* GNSS-denied */}
      <section className="border-y border-line bg-panel">
        <div className="mx-auto max-w-7xl px-5 py-20">
          <div className="max-w-2xl">
            <p className="font-mono text-xs uppercase tracking-widest text-amber">The speciality</p>
            <h2 className="mt-3 text-2xl font-semibold tracking-tight text-text sm:text-3xl">Built for flying without GPS</h2>
            <p className="mt-3 text-muted">
              Visual odometry, LiDAR SLAM, optical flow: tooling to configure them, check them before take-off, and
              respond when GPS fails in flight.
            </p>
          </div>
          <div className="mt-10 grid gap-4 sm:grid-cols-2 lg:grid-cols-3">
            {gnss.map(([t, b]) => (
              <div key={t} className="rounded-xl border border-line bg-ink p-5">
                <h3 className="font-medium text-text">{t}</h3>
                <p className="mt-2 text-sm leading-relaxed text-muted">{b}</p>
              </div>
            ))}
          </div>
          <Link href="/docs/gnss-denied" className="mt-8 inline-block text-sm font-medium text-green-soft hover:underline">
            Read the GNSS-denied guide →
          </Link>
        </div>
      </section>

      {/* Download */}
      <section className="mx-auto max-w-7xl px-5 py-20">
        <h2 className="text-2xl font-semibold tracking-tight text-text sm:text-3xl">Download</h2>
        <p className="mt-3 text-muted">One app, three platforms. Installers are on the GitHub releases page.</p>
        <div className="mt-10 grid gap-4 md:grid-cols-3">
          {platforms.map((p) => (
            <a
              key={p.name}
              href={site.latest}
              className="group rounded-xl border border-line p-6 transition-colors hover:border-green/60 hover:bg-panel"
            >
              <p className="text-lg font-semibold text-text">{p.name}</p>
              <p className="mt-1 text-sm text-muted">{p.detail}</p>
              <p className="mt-5 font-mono text-xs text-faint">{p.file}</p>
              <p className="mt-4 text-sm font-medium text-green-soft">Get the latest release →</p>
            </a>
          ))}
        </div>
        <p className="mt-6 text-sm text-faint">
          Prefer to compile it yourself?{" "}
          <Link href="/docs/building" className="text-muted underline underline-offset-4 hover:text-text">
            Build from source
          </Link>{" "}
          with Rust in about five minutes.
        </p>
      </section>

      <footer className="border-t border-line">
        <div className="mx-auto flex max-w-7xl flex-col gap-3 px-5 py-8 text-sm text-faint sm:flex-row sm:items-center sm:justify-between">
          <p>
            {site.name} is licensed under GPL-3.0. Independent project; not affiliated with or endorsed by ArduPilot.
          </p>
          <div className="flex gap-5">
            <Link href="/docs" className="hover:text-muted">
              Docs
            </Link>
            <a href={site.repo} className="hover:text-muted">
              GitHub
            </a>
            <a href={`${site.repo}/issues`} className="hover:text-muted">
              Issues
            </a>
          </div>
        </div>
      </footer>
    </main>
  );
}
