import type { ReactNode } from 'react'

const shapes: Record<string, ReactNode> = {
  play: <path d="m9 5 11 7-11 7Z" fill="currentColor" stroke="none" />,
  pause: <path d="M9 5v14M15 5v14" strokeWidth="3" />,
  previous: <><path d="M6 6v12" /><path d="m17 6-8 6 8 6Z" fill="currentColor" stroke="none" /></>,
  next: <><path d="M18 6v12" /><path d="m7 6 8 6-8 6Z" fill="currentColor" stroke="none" /></>,
  chevron: <path d="m6 9 6 6 6-6" />,
  arrow: <path d="M4 12h15m-6-6 6 6-6 6" />,
  plus: <path d="M12 5v14M5 12h14" />,
  expand: <path d="M9 4H4v5m11-5h5v5M4 15v5h5m11-5v5h-5" />,
  loop: <path d="m16 2 4 4-4 4M4 11V9a3 3 0 0 1 3-3h13M8 22l-4-4 4-4m12-1v2a3 3 0 0 1-3 3H4" />,
  curve: <path d="M3 18h18M4 13h4l3-7 4 6 5-4" />,
  camera: <><path d="M4 7h4l2-3h4l2 3h4v13H4Z" /><circle cx="12" cy="13" r="3" /></>,
}

export function Icon({ name, size = 16 }: { name: keyof typeof shapes; size?: number }) {
  return (
    <svg aria-hidden="true" width={size} height={size} viewBox="0 0 24 24"
         fill="none" stroke="currentColor" strokeWidth="1.7" strokeLinecap="round" strokeLinejoin="round">
      {shapes[name]}
    </svg>
  )
}
