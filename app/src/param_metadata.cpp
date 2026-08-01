#include "param_metadata.h"

#include <QFile>
#include <QXmlStreamReader>

QHash<QString, QString>& ParamMetadata::shortDescriptions()
{
  static QHash<QString, QString> descriptions;
  return descriptions;
}

bool& ParamMetadata::loaded()
{
  static bool isLoaded = false;
  return isLoaded;
}

void ParamMetadata::ensureLoaded()
{
  if (loaded())
  {
    return;
  }
  loaded() = true;  // even on failure, don't retry every call

  QFile file(":/parameters.xml");
  if (!file.open(QIODevice::ReadOnly))
  {
    return;
  }

  QXmlStreamReader xml(&file);
  QString currentParamName;
  bool inParameter = false;

  while (!xml.atEnd() && !xml.hasError())
  {
    const QXmlStreamReader::TokenType token = xml.readNext();

    if (token == QXmlStreamReader::StartElement)
    {
      if (xml.name() == QLatin1String("parameter"))
      {
        currentParamName = xml.attributes().value("name").toString();
        inParameter = true;
      }
      else if (inParameter && xml.name() == QLatin1String("short_desc") && !currentParamName.isEmpty())
      {
        const QString desc = xml.readElementText().trimmed();
        if (!desc.isEmpty())
        {
          shortDescriptions().insert(currentParamName, desc);
        }
      }
    }
    else if (token == QXmlStreamReader::EndElement && xml.name() == QLatin1String("parameter"))
    {
      inParameter = false;
      currentParamName.clear();
    }
  }
}

QString ParamMetadata::shortDescription(const QString& paramName)
{
  ensureLoaded();
  return shortDescriptions().value(paramName);
}
