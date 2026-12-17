import { computed, onMounted, onUnmounted, reactive, ref } from 'vue'

// 侧栏与遥控共享显示行为，绝不在这里修改输入源或控制权。
export function useDock(initialPinned: boolean, onHide?: () => void) {
  const pinned = ref(initialPinned)
  const temporary = ref(false)
  const visible = computed(() => pinned.value || temporary.value)
  let timer: number | undefined
  let inside = false
  let suppressHover = false
  function cancel() {
    if (timer !== undefined) window.clearTimeout(timer)
    timer = undefined
  }
  function openTemporary(delay = 0) {
    cancel()
    if (visible.value || (delay && suppressHover)) return
    if (delay) timer = window.setTimeout(() => { temporary.value = true }, delay)
    else temporary.value = true
  }
  function collapse() {
    cancel()
    if (visible.value) onHide?.()
    suppressHover = inside
    temporary.value = false
    pinned.value = false
  }
  function pin() {
    cancel()
    pinned.value = true
    temporary.value = false
  }
  function togglePinned() {
    if (pinned.value) collapse()
    else pin()
  }
  function enter() {
    inside = true
    cancel()
  }
  function leave(event: Event) {
    inside = false
    suppressHover = false
    cancel()
    if (pinned.value || !temporary.value) return
    const panel = event.currentTarget as HTMLElement
    timer = window.setTimeout(() => {
      if (pinned.value || inside) return
      const focused = document.activeElement
      if (focused && panel.contains(focused) && focused.matches(':focus-visible, input, select, textarea')) return
      collapse()
    }, 180)
  }
  function focusOut(event: FocusEvent) {
    const panel = event.currentTarget as HTMLElement
    if (!inside && !panel.contains(event.relatedTarget as Node | null)) leave(event)
  }
  function closeTemporary() {
    cancel()
    inside = false
    suppressHover = false
    if (!pinned.value) collapse()
  }
  onMounted(() => window.addEventListener('blur', closeTemporary))
  onUnmounted(() => {
    window.removeEventListener('blur', closeTemporary)
    cancel()
  })
  return reactive({ pinned, visible, openTemporary, pin, togglePinned, collapse, enter, leave, focusOut, closeTemporary })
}
