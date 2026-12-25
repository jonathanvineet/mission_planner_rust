import type { ReactNode } from "react";

export function Steps({ children }: { children: ReactNode }) {
  return (
    <div className="steps ml-3 border-l border-line pl-7 [counter-reset:step] [&>h3]:relative [&>h3]:[counter-increment:step] [&>h3]:before:absolute [&>h3]:before:-left-[2.65rem] [&>h3]:before:flex [&>h3]:before:h-7 [&>h3]:before:w-7 [&>h3]:before:items-center [&>h3]:before:justify-center [&>h3]:before:rounded-full [&>h3]:before:border [&>h3]:before:border-line-strong [&>h3]:before:bg-raised [&>h3]:before:font-mono [&>h3]:before:text-xs [&>h3]:before:text-muted [&>h3]:before:content-[counter(step)]">
      {children}
    </div>
  );
}
