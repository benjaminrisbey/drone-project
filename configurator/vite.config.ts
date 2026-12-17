import { fileURLToPath } from 'node:url'
import { defineConfig, searchForWorkspaceRoot } from 'vite'

// The tests read the example packets the firmware's tests share, which live outside this
// folder (firmware/tests/settings_link/packets.txt). Vite reads only files inside it unless told
// otherwise, and Vitest's cache can skip the step that would let that one file through, so
// the folder is allowed here, beside what Vite allows by default.
export default defineConfig({
  server: {
    fs: {
      allow: [
        searchForWorkspaceRoot(process.cwd()),
        fileURLToPath(
          new URL('../firmware/tests/settings_link', import.meta.url),
        ),
      ],
    },
  },
})
