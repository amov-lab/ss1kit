/**
 * Vue Router 配置
 */

import { createRouter, createWebHashHistory } from 'vue-router'

const routes = [
  {
    // [ss1] FAST-LIVO2 on the SpaceSense S1: start/stop + colored map, trajectory, camera
    path: '/',
    name: 'FastLivo',
    component: () => import('../components/ss1/FastLivoView.vue'),
    meta: { title: 'SS1 FAST-LIVO2' }
  }
]

const router = createRouter({
  history: createWebHashHistory(),   // [ss1] served as static files by the backend: no server-side route fallback
  routes
})

// 路由守卫
router.beforeEach((to, from, next) => {
  // 设置页面标题
  if (to.meta.title) {
    document.title = `${to.meta.title} - ROS2 Web Visualization`
  }
  next()
})

export default router
