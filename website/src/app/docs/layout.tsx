import { Pager } from "@/components/pager";
import { Sidebar } from "@/components/sidebar";

export default function DocsLayout({ children }: LayoutProps<"/docs">) {
  return (
    <div className="mx-auto w-full max-w-7xl flex-1 px-5 py-10 lg:grid lg:grid-cols-[230px_minmax(0,1fr)] lg:gap-14">
      <aside>
        <Sidebar />
      </aside>
      <main className="min-w-0 max-w-3xl">
        <article className="doc">{children}</article>
        <Pager />
      </main>
    </div>
  );
}
