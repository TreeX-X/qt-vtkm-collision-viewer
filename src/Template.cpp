#include "include/Template.hpp"
#include "ui_Template.h"

Template::Template(QWidget* parent)
{
  ui->setupUi(this);
  this->setWindowTitle(QStringLiteral("Template Window"));
}

Template::~Template() { delete ui; }

QWidget* Template::Create(QWidget* parent) { return new Template(parent); }

void     Template::exampleFunction() { qDebug() << "exampleFunction invoked"; }