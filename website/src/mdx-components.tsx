import type { MDXComponents } from "mdx/types";
import Link from "next/link";
import { Callout } from "@/components/callout";
import { CodeBlock } from "@/components/code-block";
import { OsTabs } from "@/components/os-tabs";
import { Steps } from "@/components/steps";

const components: MDXComponents = {
  pre: (props) => <CodeBlock {...props} />,
  a: ({ href = "", ...props }) =>
    href.startsWith("/") || href.startsWith("#") ? <Link href={href} {...props} /> : <a href={href} {...props} />,
  Callout,
  OsTabs,
  Steps,
};

export function useMDXComponents(): MDXComponents {
  return components;
}
