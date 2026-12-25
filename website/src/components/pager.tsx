"use client";

import Link from "next/link";
import { usePathname } from "next/navigation";
import { flatNav } from "@/lib/nav";
import { site } from "@/lib/site";

export function Pager() {
  const pathname = usePathname();
  const i = flatNav.findIndex((n) => n.href === pathname);
  const prev = i > 0 ? flatNav[i - 1] : undefined;
  const next = i >= 0 && i < flatNav.length - 1 ? flatNav[i + 1] : undefined;
  const file = pathname === "/docs" ? "page.mdx" : `${pathname.replace(/^\/docs\//, "")}/page.mdx`;

  return (
    <div className="mt-16 border-t border-line pt-8">
      <div className="grid gap-3 sm:grid-cols-2">
        {prev ? (
          <Link href={prev.href} className="group rounded-lg border border-line p-4 hover:border-line-strong hover:bg-panel">
            <span className="text-xs text-faint">Previous</span>
            <span className="mt-1 block font-medium text-text group-hover:text-green-soft">← {prev.title}</span>
          </Link>
        ) : (
          <span />
        )}
        {next && (
          <Link href={next.href} className="group rounded-lg border border-line p-4 text-right hover:border-line-strong hover:bg-panel">
            <span className="text-xs text-faint">Next</span>
            <span className="mt-1 block font-medium text-text group-hover:text-green-soft">{next.title} →</span>
          </Link>
        )}
      </div>
      <a
        href={`${site.repo}/edit/main/website/src/app/docs/${file}`}
        className="mt-6 inline-block text-sm text-faint hover:text-muted"
      >
        Edit this page on GitHub
      </a>
    </div>
  );
}
