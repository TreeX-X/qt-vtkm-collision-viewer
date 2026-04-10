#include "Template.hpp"
#include <QApplication>

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);

  QWidget*     wnd = Template::Create(nullptr);
  wnd->show();

  int code = app.exec();
  delete wnd;
  return code;
}