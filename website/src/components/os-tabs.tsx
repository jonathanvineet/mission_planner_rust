"use client";

import { type ReactNode, useState, useSyncExternalStore } from "react";

type Os = "macos" | "windows" | "linux";
const labels: Record<Os, string> = { macos: "macOS", windows: "Windows", linux: "Linux" };

const noop = () => () => {};

function detect(): Os {
  const ua = navigator.userAgent.toLowerCase();
  if (ua.includes("win")) return "windows";
  if (ua.includes("linux") || ua.includes("x11")) return "linux";
  return "macos";
}

export function OsTabs({ macos, windows, linux }: Record<Os, ReactNode>) {
  const detected = useSyncExternalStore(noop, detect, () => null);
  const [picked, setOs] = useState<Os | null>(null);
  const os: Os = picked ?? detected ?? "macos";
  const panels = { macos, windows, linux };

  return (
    <div className="rounded-lg border border-line">
      <div role="tablist" aria-label="Operating system" className="flex border-b border-line bg-panel px-2">
        {(Object.keys(labels) as Os[]).map((k) => (
          <button
            key={k}
            role="tab"
            type="button"
            aria-selected={os === k}
            onClick={() => setOs(k)}
            className={`-mb-px border-b-2 px-4 py-2.5 text-sm transition-colors ${
              os === k ? "border-green text-text" : "border-transparent text-muted hover:text-text"
            }`}
          >
            {labels[k]}
          </button>
        ))}
      </div>
      <div role="tabpanel" className="doc space-y-4 px-5 py-5 [&>*+*]:mt-4">
        {panels[os]}
      </div>
    </div>
  );
}
