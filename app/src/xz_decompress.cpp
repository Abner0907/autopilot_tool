#include "xz_decompress.h"

extern "C" {
#include "xz.h"
}

#include <QAtomicInt>

namespace xzdecompress
{
namespace
{
// xz_crc32_init()/xz_crc64_init() fill static tables and must run once
// before the first decode. Guarded rather than left to the caller, since
// both entry points here can be the first one reached.
void ensureTables()
{
  static QAtomicInt initialised(0);
  if (initialised.testAndSetOrdered(0, 1))
  {
    xz_crc32_init();
    xz_crc64_init();
  }
}

QString describe(xz_ret ret)
{
  switch (ret)
  {
    case XZ_MEM_ERROR:
      return "out of memory";
    case XZ_MEMLIMIT_ERROR:
      return "the stream needs a larger dictionary than the decoder allows";
    case XZ_FORMAT_ERROR:
      return "not an .xz file";
    case XZ_OPTIONS_ERROR:
      return "the stream uses .xz options this decoder does not support";
    case XZ_DATA_ERROR:
      return "the compressed data is corrupt";
    case XZ_BUF_ERROR:
      return "the compressed data is truncated";
    default:
      return "unknown decoder error";
  }
}
}  // namespace

bool looksLikeXz(const QByteArray& data)
{
  static const char kMagic[6] = { '\xfd', '7', 'z', 'X', 'Z', '\0' };
  return data.size() >= 6 && memcmp(data.constData(), kMagic, sizeof(kMagic)) == 0;
}

QByteArray decompress(const QByteArray& compressed, QString* error, qint64 sizeLimit)
{
  const auto fail = [error](const QString& message) {
    if (error)
    {
      *error = message;
    }
    return QByteArray();
  };

  if (error)
  {
    error->clear();
  }
  if (compressed.isEmpty())
  {
    return fail("no data to decompress");
  }
  if (!looksLikeXz(compressed))
  {
    return fail("not an .xz file");
  }

  ensureTables();

  // XZ_SINGLE would need the whole output up front, which means knowing the
  // size before decoding; XZ_DYNALLOC allocates the dictionary the stream
  // header declares, up to this limit.
  //
  // 64 MiB because that is what `xz -9` declares, and that is how PX4
  // compresses parameters.json - a smaller cap rejects the very file this
  // exists to read. The dictionary is allocated once per decode and freed
  // with the decoder, and only for the size the stream actually asks for.
  constexpr uint32_t kDictMax = 64u << 20;
  xz_dec* decoder = xz_dec_init(XZ_DYNALLOC, kDictMax);
  if (!decoder)
  {
    return fail("out of memory");
  }

  QByteArray out;
  QByteArray window(64 * 1024, Qt::Uninitialized);

  xz_buf buf{};
  buf.in = reinterpret_cast<const uint8_t*>(compressed.constData());
  buf.in_pos = 0;
  buf.in_size = static_cast<size_t>(compressed.size());
  buf.out = reinterpret_cast<uint8_t*>(window.data());
  buf.out_pos = 0;
  buf.out_size = static_cast<size_t>(window.size());

  QString failure;
  for (;;)
  {
    const xz_ret ret = xz_dec_run(decoder, &buf);

    // Whatever the run produced is kept whether it finished, filled the
    // window, or failed - the error path below discards it.
    out.append(window.constData(), static_cast<int>(buf.out_pos));
    buf.out_pos = 0;

    if (out.size() > sizeLimit)
    {
      failure = sizeLimit >= 1024 * 1024
                    ? QString("the decompressed data is larger than the %1 MB limit").arg(sizeLimit / (1024 * 1024))
                    : QString("the decompressed data is larger than the %1 byte limit").arg(sizeLimit);
      break;
    }
    if (ret == XZ_STREAM_END)
    {
      break;
    }
    if (ret != XZ_OK)
    {
      failure = describe(ret);
      break;
    }
    // XZ_OK with nothing consumed and nothing produced would spin.
    if (buf.in_pos == buf.in_size && buf.out_pos == 0 && out.isEmpty())
    {
      failure = "the compressed data is truncated";
      break;
    }
  }

  xz_dec_end(decoder);
  if (!failure.isEmpty())
  {
    return fail(failure);
  }
  return out;
}
}  // namespace xzdecompress
