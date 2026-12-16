#include "KeyJog.h"

#include <QGuiApplication>
#include <QKeyEvent>

#include "Controller.h"

namespace z1 {

KeyJog::KeyJog(Controller *studio, QObject *parent) : QObject(parent), studio_(studio) {
  const int up[6] = {Qt::Key_Q, Qt::Key_W, Qt::Key_E, Qt::Key_R, Qt::Key_T, Qt::Key_Y};
  const int down[6] = {Qt::Key_A, Qt::Key_S, Qt::Key_D, Qt::Key_F, Qt::Key_G, Qt::Key_H};
  for (int i = 0; i < 6; ++i) {
    map_.insert(up[i], {J1 + i, +1});
    map_.insert(down[i], {J1 + i, -1});
  }
  map_.insert(Qt::Key_Down, {Gripper, +1});   // z1_ctrl: ValueAction("down", "up", 1.)
  map_.insert(Qt::Key_Up, {Gripper, -1});
  map_.insert(Qt::Key_X, {Rail, +1});
  map_.insert(Qt::Key_Z, {Rail, -1});
  qApp->installEventFilter(this);
  connect(qApp, &QGuiApplication::applicationStateChanged, this, [this](Qt::ApplicationState s) {
    if (s != Qt::ApplicationActive)
      releaseAll();
  });
}

bool KeyJog::eventFilter(QObject *obj, QEvent *e) {
  if (e->type() != QEvent::KeyPress && e->type() != QEvent::KeyRelease)
    return QObject::eventFilter(obj, e);
  // Events reach the filter once per receiver in the delivery chain; act on the window only.
  if (suspended_ || !obj->isWindowType())
    return false;
  auto *k = static_cast<QKeyEvent *>(e);
  if (k->key() == Qt::Key_QuoteLeft || k->key() == Qt::Key_Equal) {
    QObject *focus = QGuiApplication::focusObject();
    const bool typing = focus && (focus->inherits("QQuickTextInput") || focus->inherits("QQuickTextEdit"));
    if (typing || (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)))
      return false;
    if (e->type() == QEvent::KeyPress && !k->isAutoRepeat()) {
      if (k->key() == Qt::Key_QuoteLeft)
        studio_->backToStart();
      else
        studio_->calibrate();
    }
    return true;
  }
  const auto it = map_.constFind(k->key());
  if (it == map_.constEnd())
    return false;
  if (e->type() == QEvent::KeyPress) {
    QObject *focus = QGuiApplication::focusObject();
    const bool typing = focus && (focus->inherits("QQuickTextInput") || focus->inherits("QQuickTextEdit"));
    if (typing || (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)))
      return false;
    if (!k->isAutoRepeat() && !held_.contains(k->key())) {
      held_.insert(k->key());
      update(it->first);
    }
    return true;
  }
  if (k->isAutoRepeat())
    return held_.contains(k->key());
  if (held_.remove(k->key())) {
    update(it->first);
    return true;
  }
  return false;
}

void KeyJog::update(int dof) {
  int dir = 0;
  for (int key : std::as_const(held_)) {
    const auto m = map_.value(key);
    if (m.first == dof)
      dir += m.second;
  }
  studio_->jog(dof, dir);
}

void KeyJog::releaseAll() {
  const QSet<int> keys = held_;
  held_.clear();
  for (int key : keys)
    update(map_.value(key).first);
}

}  // namespace z1
