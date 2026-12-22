#include <Connect/Cli.hpp>
#include <Hal/Ble.hpp>
#include <Stream/Printer.hpp>
#include <cstring>
#include <string>
#include <unity.h>

using Cli = Espfc::Connect::Cli;
using CliCmd = Espfc::CliCmd;
using Model = Espfc::Model;

class StreamMock : public Espfc::Stream::Writable
{
public:
  StreamMock(): _buffer("") {}
  size_t write(uint8_t c) override
  {
    _buffer += static_cast<char>(c);
    return 1;
  }
  size_t write(const uint8_t* buffer, size_t size) override
  {
    _buffer.append(reinterpret_cast<const char*>(buffer), size);
    return size;
  }
  int availableForWrite() override
  {
    return 0;
  }
  void flush() override
  {
    _buffer.clear();
  }
  bool isTxFifoEmpty() override
  {
    return true;
  }
  const char* c_str() const
  {
    return _buffer.c_str();
  }
  std::string str() const
  {
    return _buffer;
  }

private:
  std::string _buffer;
};

static StreamMock stream;
static Espfc::Stream::Printer printer{stream};

void setUp(void)
{
  stream.flush();
}

void tearDown(void)
{
  stream.flush();
}

void test_cli_init()
{
  Model model;
  Cli cli{model};
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);
  TEST_ASSERT_NOT_NULL(cli._params);
}

void test_cli_not_enter_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('h', cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
}

void test_cli_enter_leave_non_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process(0x02, cmd, printer);
  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  cli.process(0x03, cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  auto result = stream.str();
  TEST_ASSERT_EQUAL(2, result.length());
  TEST_ASSERT_EQUAL(0x02, result[0]);
  TEST_ASSERT_EQUAL(0x03, result[1]);
}

void test_cli_configurator_handshake()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_TRUE(cli._interactive);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_TRUE(result.find("Entering CLI Mode") != std::string::npos);

  stream.flush();

  // CTRL-D (0x04) is used to exit CLI mode
  cli.process(0x04, cmd, printer);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("leaving CLI mode"));
}

void test_cli_process_comment()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("command # comment"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(17, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
  TEST_ASSERT_EQUAL_STRING("command # comment", cmd.buff);
  TEST_ASSERT_EQUAL(8, std::string{cmd.buff}.find("# comment"));

  TEST_ASSERT_TRUE(cli._active);
  TEST_ASSERT_TRUE(cli._interactive);

  cli.process('\n', cmd, printer);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# command # comment"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("unknown command: command"));
}

void test_cli_overflow()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (size_t i = 0; i < sizeof(cmd.buff) + 2; ++i)
  {
    cli.process('a', cmd, printer);
  }

  TEST_ASSERT_EQUAL(sizeof(cmd.buff) - 1, cmd.index);
  TEST_ASSERT_EQUAL_STRING(std::string(sizeof(cmd.buff) - 1, 'a').c_str(), cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);
}

void test_cli_process_help()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("help"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(4, cmd.index);
  TEST_ASSERT_EQUAL_STRING("help", cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[cmd.index]);

  cli.process('\n', cmd, printer);

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("defaults"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("reboot"));
}

void test_cli_process_help_non_interactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  for (char c : std::string("\02help\n\03"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_EQUAL(0x02, result[0]);
  TEST_ASSERT_EQUAL(0x03, result[result.length() - 1]);
  TEST_ASSERT_EQUAL(1, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("defaults"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("reboot"));
}

void test_cli_get_mixer_type()
{
  Model model;
  model.config.mixer.type = 0;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("get mixer_type\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("set mixer_type NONE"));
}

void test_cli_set_mixer_type()
{
  Model model;
  model.config.mixer.type = 0;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("set mixer_type QUADX\n"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(Espfc::FC_MIXER_QUADX, model.config.mixer.type);
}

void test_cli_bf_get_mag_calibration()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("get mag_calibration\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("mag_calibration ="));
}

void test_cli_bf_sensor_hardware()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  for (char c : std::string("sensor_hardware\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(0, result.length());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("gyro: NONE,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("acc: NONE,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("baro: AUTO,"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("mag: AUTO,"));
}

void test_cli_ble_status()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);

  auto runBle = [&]() {
    stream.flush();
    for (char c : std::string("ble\n"))
    {
      cli.process(c, cmd, printer);
    }
    return stream.str();
  };

  auto result = runBle();
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("   MAC: "));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("STATUS: OFF"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("   MTU: "));

  Hal::Ble::begin("esp-fc-test");
  Hal::Ble::setEnabled(false);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: PAUSED"));

  Hal::Ble::setEnabled(true);
  Hal::Ble::setConnected(false);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: ADVERTISING"));

  Hal::Ble::setConnected(true);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, runBle().find("STATUS: CONNECTED"));
}

static void fill(CliCmd& cmd, const char* s)
{
  std::strncpy(cmd.buff, s, sizeof(cmd.buff) - 1);
  cmd.index = std::strlen(cmd.buff);
}

void test_cli_parse_empty()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.parse(cmd);
  TEST_ASSERT_NULL(cmd.args[0]);
}

void test_cli_parse_single()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "help");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("help", cmd.args[0]);
  TEST_ASSERT_NULL(cmd.args[1]);
}

void test_cli_parse_multiple_args()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "set mixer_type QUADX");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("set", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("mixer_type", cmd.args[1]);
  TEST_ASSERT_EQUAL_STRING("QUADX", cmd.args[2]);
  TEST_ASSERT_NULL(cmd.args[3]);
}

void test_cli_parse_whitespace()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "  get \t  mixer_type\t ");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("get", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("mixer_type", cmd.args[1]);
  TEST_ASSERT_NULL(cmd.args[2]);
}

void test_cli_parse_comment()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "get foo # bar baz");
  cli.parse(cmd);
  TEST_ASSERT_EQUAL_STRING("get", cmd.args[0]);
  TEST_ASSERT_EQUAL_STRING("foo", cmd.args[1]);
  TEST_ASSERT_NULL(cmd.args[2]);
}

void test_cli_parse_comment_only()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "# comment");
  cli.parse(cmd);
  TEST_ASSERT_NULL(cmd.args[0]);
}

void test_cli_parse_max_args()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  fill(cmd, "a0 a1 a2 a3 a4 a5 a6 a7 a8 a9 a10 a11 a12 a13");
  cli.parse(cmd);
  for (size_t i = 0; i < Espfc::CLI_ARGS_SIZE; ++i)
  {
    TEST_ASSERT_NOT_NULL(cmd.args[i]);
    TEST_ASSERT_EQUAL_STRING(("a" + std::to_string(i)).c_str(), cmd.args[i]);
  }
}

void test_cli_backspace_removes_last_char()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  for (char c : std::string("helx"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_FALSE(cli.process('\b', cmd, printer));
  TEST_ASSERT_EQUAL(3, cmd.index);
  TEST_ASSERT_EQUAL_STRING("hel", cmd.buff);
  TEST_ASSERT_EQUAL(0, cmd.buff[3]);
}

void test_cli_backspace_empty_buffer()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  cli.process('\b', cmd, printer);
  cli.process('\b', cmd, printer);

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
}

void test_cli_backspace_multiple()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  for (char c : std::string("abc\b\b\b\b"))
  {
    cli.process(c, cmd, printer);
  }

  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL_STRING("", cmd.buff);

  cli.process('x', cmd, printer);
  TEST_ASSERT_EQUAL(1, cmd.index);
  TEST_ASSERT_EQUAL_STRING("x", cmd.buff);
}

void test_cli_backspace_then_execute()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  cli.process('#', cmd, printer);
  stream.flush();
  for (char c : std::string("helpx\b\n"))
  {
    cli.process(c, cmd, printer);
  }

  auto result = stream.str();
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# help"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("available commands"));
  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
}

void test_cli_backspace_inactive()
{
  Model model;
  Cli cli{model};
  CliCmd cmd;

  TEST_ASSERT_FALSE(cli.process('\b', cmd, printer));
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);
  TEST_ASSERT_EQUAL(0, cmd.index);
  TEST_ASSERT_EQUAL(0, cmd.buff[0]);
  TEST_ASSERT_EQUAL(0, stream.str().length());
}

void test_cli_process_buffer()
{
  Model model;
  Cli cli{model};

  cli.processBuffer("# comment\nset mixer_type QUADX\nset input_min 1050\n", printer);

  TEST_ASSERT_EQUAL(Espfc::FC_MIXER_QUADX, model.config.mixer.type);
  TEST_ASSERT_EQUAL(1050, model.config.input.minRc);
  TEST_ASSERT_FALSE(cli._active);
  TEST_ASSERT_FALSE(cli._interactive);

  auto result = stream.str();
  TEST_ASSERT_EQUAL(0x02, result.front());
  TEST_ASSERT_EQUAL(0x03, result.back());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, result.find("# set mixer_type QUADX"));
}

void test_cli_process_buffer_last_line_without_endl()
{
  Model model;
  Cli cli{model};

  cli.processBuffer("set input_min 1050", printer);

  TEST_ASSERT_EQUAL(1050, model.config.input.minRc);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_cli_init);
  RUN_TEST(test_cli_not_enter_interactive);
  RUN_TEST(test_cli_enter_leave_non_interactive);
  RUN_TEST(test_cli_configurator_handshake);
  RUN_TEST(test_cli_process_comment);
  RUN_TEST(test_cli_overflow);
  RUN_TEST(test_cli_process_help);
  RUN_TEST(test_cli_process_help_non_interactive);
  RUN_TEST(test_cli_get_mixer_type);
  RUN_TEST(test_cli_set_mixer_type);
  RUN_TEST(test_cli_bf_get_mag_calibration);
  RUN_TEST(test_cli_bf_sensor_hardware);
  RUN_TEST(test_cli_ble_status);
  RUN_TEST(test_cli_parse_empty);
  RUN_TEST(test_cli_parse_single);
  RUN_TEST(test_cli_parse_multiple_args);
  RUN_TEST(test_cli_parse_whitespace);
  RUN_TEST(test_cli_parse_comment);
  RUN_TEST(test_cli_parse_comment_only);
  RUN_TEST(test_cli_parse_max_args);
  RUN_TEST(test_cli_backspace_removes_last_char);
  RUN_TEST(test_cli_backspace_empty_buffer);
  RUN_TEST(test_cli_backspace_multiple);
  RUN_TEST(test_cli_backspace_then_execute);
  RUN_TEST(test_cli_backspace_inactive);
  RUN_TEST(test_cli_process_buffer);
  RUN_TEST(test_cli_process_buffer_last_line_without_endl);
  return UNITY_END();
}