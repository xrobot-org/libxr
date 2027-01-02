/// `Terminal` 的输入解析片段 / Input-parsing fragment of `Terminal`

/**
 * @brief 解析输入数据流 / Parse input data stream
 * @param raw_data 输入原始数据 / Input raw data
 * @pre 调用方须持有 `write_mutex_` / Caller must hold `write_mutex_`.
 */
void Parse(RawData& raw_data)
{
  char* buff = static_cast<char*>(raw_data.addr_);
  for (size_t i = 0; i < raw_data.size_; i++)
  {
    HandleCharacter(buff[i]);
  }
}

/**
 * @brief 处理 ANSI 序列后续字符 / Handle follow-up chars of ANSI sequence
 * @note 仅识别箭头键尾字符，其余静默忽略 / Recognizes arrow-key tails only; others
 * ignored
 */
void HandleAnsiCharacter(char data)
{
  if (flag_ansi_ == 1)
  {
    if (std::isprint(static_cast<unsigned char>(data)))
    {
      flag_ansi_++;
    }
    else
    {
      flag_ansi_ = 0;
    }
  }
  else if (flag_ansi_ == 2)
  {
    switch (data)
    {
      case 'A':
        if (history_index_ < static_cast<int>(history_count_) - 1)
        {
          history_index_++;
          ShowHistory();
        }
        break;
      case 'B':
        if (history_index_ >= 0)
        {
          history_index_--;
          ShowHistory();
        }
        break;
      case 'C':
        if (history_index_ >= 0)
        {
          CopyHistoryToInputLine();
          ShowHistory();
        }
        if (offset_ < 0)
        {
          offset_++;
          WriteOutput(ConstRawData(KEY_RIGHT, sizeof(KEY_RIGHT) - 1));
        }

        break;
      case 'D':
        if (history_index_ >= 0)
        {
          CopyHistoryToInputLine();
          ShowHistory();
        }
        if (offset_ + static_cast<int>(input_len_) > 0)
        {
          offset_--;
          WriteOutput(ConstRawData(KEY_LEFT, sizeof(KEY_LEFT) - 1));
        }
        break;
      default:
        break;
    }

    flag_ansi_ = 0;
  }
}

/**
 * @brief 处理控制字符（换行、删除、制表符等） / Handle control chars (newline, delete,
 *        tab)
 * @param data 输入控制字符 / Input control character
 * @pre 调用方须持有 `write_mutex_` / Caller must hold `write_mutex_`.
 * @note 自动抑制 `\r\n`/`\n\r` 重复的第二字节 / Suppresses second byte of `\r\n`/`\n\r`
 *       pair.
 */
void HandleControlCharacter(char data)
{
  if (data != '\r' && data != '\n')
  {
    linefeed_flag_ = false;
    linefeed_char_ = '\0';
  }

  switch (data)
  {
    case '\n':
    case '\r':
      if (linefeed_flag_ && data != linefeed_char_)
      {
        linefeed_flag_ = false;
        linefeed_char_ = '\0';
        return;
      }
      linefeed_flag_ = true;
      linefeed_char_ = data;
      if (history_index_ >= 0)
      {
        CopyHistoryToInputLine();
      }
      LineFeed();
      if (line_truncated_)
      {
        ShowTruncatedLineNotice();
        line_truncated_ = false;
      }
      if (input_len_ > 0)
      {
        ExecuteCommand();
        arg_number_ = 0;
      }
      ShowHeader();
      input_len_ = 0;
      input_line_[0] = '\0';
      offset_ = 0;
      break;
    case 0x7f:
    case '\b':
      DeleteChar();
      break;
    case '\t':
      AutoComplete();
      break;
    case '\033':
      flag_ansi_ = 1;
      break;
    default:
      break;
  }
}

/**
 * @brief 处理单个输入字符并分发 / Dispatch single input character
 * @param data 输入字符 / Input character
 * @pre 调用方须持有 `write_mutex_` / Caller must hold `write_mutex_`.
 */
void HandleCharacter(char data)
{
  if (data != '\r' && data != '\n')
  {
    linefeed_flag_ = false;
    linefeed_char_ = '\0';
  }

  if (flag_ansi_)
  {
    HandleAnsiCharacter(data);
  }
  else if (std::isprint(static_cast<unsigned char>(data)))
  {
    DisplayChar(data);
  }
  else
  {
    HandleControlCharacter(data);
  }
}
