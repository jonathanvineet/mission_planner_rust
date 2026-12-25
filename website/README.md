# Mission Planner RS — website

Landing page and user documentation, built with Next.js (App Router) and MDX.

```sh
npm install
npm run dev      # http://localhost:3000
npm run build    # production build (all pages are static)
npm run lint
```

## Layout

- `src/app/page.tsx` — landing page
- `src/app/docs/**/page.mdx` — documentation pages (one folder per route)
- `src/lib/nav.ts` — sidebar order; add new pages here
- `src/lib/site.ts` — repo URLs and version
- `src/components/` — `Callout`, `OsTabs`, `Steps`, code blocks with copy buttons (usable in any `.mdx`)

## Deploying to Vercel

Import the GitHub repository in Vercel and set **Root Directory** to `website`. The framework
(Next.js) is detected automatically; no other settings are needed.
