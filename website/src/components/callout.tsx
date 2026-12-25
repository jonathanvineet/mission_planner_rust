import type { ReactNode } from "react";

const styles = {
  note: { bar: "border-l-green", label: "Note", tone: "text-green-soft" },
  warning: { bar: "border-l-amber", label: "Warning", tone: "text-amber" },
  danger: { bar: "border-l-red", label: "Safety", tone: "text-red" },
} as const;

export function Callout({
  type = "note",
  title,
  children,
}: {
  type?: keyof typeof styles;
  title?: string;
  children: ReactNode;
}) {
  const s = styles[type];
  return (
    <div className={`rounded-r-lg border border-l-[3px] border-line ${s.bar} bg-panel px-4 py-3 [&>p]:m-0 [&>p+p]:mt-2`}>
      <p className={`!mb-1 text-sm font-semibold ${s.tone}`}>{title ?? s.label}</p>
      {children}
    </div>
  );
}
