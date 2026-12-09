// Small helpers for working with the page.

/**
 * The element in index.html with this id. A missing one, or one of another kind, is a mistake
 * in index.html, so this throws and says which.
 */
export function byId<T extends HTMLElement>(id: string, kind: new () => T): T {
  const element = document.getElementById(id)
  if (!(element instanceof kind)) {
    throw new Error(`index.html needs a ${kind.name} with id="${id}"`)
  }
  return element
}

/** A new element, with text in it if any is given. */
export function make<Tag extends keyof HTMLElementTagNameMap>(
  tag: Tag,
  text = '',
): HTMLElementTagNameMap[Tag] {
  const element = document.createElement(tag)
  element.textContent = text
  return element
}

/** Hands the user a text file to save, the way a download link does. */
export function saveTextFile(fileName: string, text: string): void {
  const link = make('a')
  link.href = URL.createObjectURL(new Blob([text], { type: 'text/plain' }))
  link.download = fileName
  link.click()
  URL.revokeObjectURL(link.href)
}
