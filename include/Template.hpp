#pragma once

#ifdef ZK_API_EXPORT
#ifdef _WIN32
#define API_TEMPLATE __declspec(dllexport)
#else
#define API_TEMPLATE __attribute__((visibility("default")))
#endif
#else
#ifdef _WIN32
#define API_TEMPLATE __declspec(dllimport)
#else
#define API_TEMPLATE __attribute__((visibility("default")))
#endif
#endif

#include <QDebug>
#include <QWidget>
#include <nlohmann/json.hpp>

namespace Ui
{
  class Template;
}

class Template : public QWidget
{
  Q_OBJECT
  public:
  explicit Template(QWidget* parent = nullptr);
  ~Template() override;

  static QWidget* Create(QWidget* parent = nullptr);

  public slots:
  void exampleFunction();

  private:
  Ui::Template* ui = nullptr;
};
