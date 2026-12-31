// 行编辑、提示符显示、光标移动与历史记录展示/拷回。
// Line editing, prompt rendering, cursor movement, and history display/restore.

/// @brief 计算历史命令实际长度 / Compute stored history line length
static size_t HistoryLineSize(const HistoryLine& line)
{
  size_t size = 0;
  while (size < MAX_LINE_SIZE && line[size] != '\0')
  {
    size++;
  }
  return size;
}

/// @brief 按从新到旧偏移取历史记录（0 为最新） / Fetch history from newest (0 =
/// newest)
const HistoryLine& HistoryFromNewest(int index_from_newest)
{
  DEV_ASSERT(index_from_newest >= 0);
  DEV_ASSERT(index_from_newest < static_cast<int>(history_count_));
  const size_t offset = static_cast<size_t>(index_from_newest) + 1;
  const size_t slot =
      (history_write_index_ + (MAX_HISTORY_NUMBER - offset)) % MAX_HISTORY_NUMBER;
  return history_[slot];
}

/// @brief 按 `mode_` 输出换行符 / Emit line ending per `mode_`
void LineFeed()
{
  if (mode_ == Mode::CRLF)
  {
    WriteOutput("\r\n");
  }
  else if (mode_ == Mode::LF)
  {
    WriteOutput('\n');
  }
  else if (mode_ == Mode::CR)
  {
    WriteOutput('\r');
  }
}

/// @brief 重绘光标右侧后缀并恢复光标位置 / Redraw suffix right of cursor and restore
/// cursor
void UpdateDisplayPosition()
{
  const size_t cursor = static_cast<size_t>(static_cast<int>(input_len_) + offset_);
  WriteOutput(KEY_SAVE);
  WriteOutput(CLEAR_BEHIND);
  WriteOutput(ConstRawData(&input_line_[cursor], -offset_));
  WriteOutput(KEY_LOAD);
}

/// @brief 是否还能追加字符 / Whether input buffer has room
bool CanDisplayChar() { return input_len_ < MAX_LINE_SIZE; }

/// @brief 光标前是否有字符可删 / Whether a char precedes cursor
bool CanDeleteChar() { return static_cast<int>(input_len_) + offset_ > 0; }

/// @brief 在光标位置插入字符 / Insert char at cursor
void AddCharToInputLine(char data)
{
  DEV_ASSERT(input_len_ < MAX_LINE_SIZE);
  if (offset_ == 0)
  {
    input_line_[input_len_++] = data;
  }
  else
  {
    const size_t pos = static_cast<size_t>(static_cast<int>(input_len_) + offset_);
    std::memmove(&input_line_[pos + 1], &input_line_[pos], input_len_ - pos);
    input_line_[pos] = data;
    input_len_++;
  }
  input_line_[input_len_] = '\0';
}

/// @brief 显示字符并按需退出历史浏览模式 / Echo char and copy history line if active
void DisplayChar(char data)
{
  bool use_history = false;

  if (history_index_ >= 0)
  {
    CopyHistoryToInputLine();
    use_history = true;
  }

  if (CanDisplayChar())
  {
    AddCharToInputLine(data);
    if (use_history)
    {
      ShowHistory();
    }
    else
    {
      const size_t pos = static_cast<size_t>(static_cast<int>(input_len_) - 1 + offset_);
      WriteOutput(input_line_[pos]);
    }
    if (offset_ != 0)
    {
      UpdateDisplayPosition();
    }
  }
  else
  {
    line_truncated_ = true;
  }
}

/// @brief 在光标位置删除一个字符 / Delete char before cursor
void RemoveCharFromInputLine()
{
  DEV_ASSERT(CanDeleteChar());
  if (offset_ == 0)
  {
    input_len_--;
  }
  else
  {
    const size_t pos = static_cast<size_t>(static_cast<int>(input_len_) + offset_ - 1);
    std::memmove(&input_line_[pos], &input_line_[pos + 1], input_len_ - pos - 1);
    input_len_--;
  }
  input_line_[input_len_] = '\0';
}

/**
 * @brief  处理删除字符操作，支持回退删除，并在历史模式下更新显示
 *         Handles the delete character operation, supports backspace deletion, and
 * updates display in history mode
 */
void DeleteChar()
{
  bool use_history = false;

  if (history_index_ >= 0)
  {
    CopyHistoryToInputLine();
    use_history = true;
  }

  if (CanDeleteChar())
  {
    RemoveCharFromInputLine();
    if (use_history)
    {
      ShowHistory();
    }
    else
    {
      WriteOutput(DELETE_CHAR);
    }

    if (offset_ != 0)
    {
      UpdateDisplayPosition();
    }
  }
}

/**
 * @brief  显示终端提示符，包括当前目录信息
 *         Displays the terminal prompt, including the current directory information
 */
void ShowHeader()
{
  WriteOutput(ConstRawData(ramfs_.root_.GetName(), strlen(ramfs_.root_.GetName())));
  if (current_dir_ == &ramfs_.root_)
  {
    WriteOutput(":/");
  }
  else
  {
    WriteOutput(":");
    WriteOutput(current_dir_->GetName());
  }

  WriteOutput("$ ");
}

/// 输出输入行被截断为 MAX_LINE_SIZE 的提示 / Print line-truncated notice (MAX_LINE_SIZE)
void ShowTruncatedLineNotice()
{
  char digits[20];
  size_t pos = sizeof(digits);
  size_t value = MAX_LINE_SIZE;
  do
  {
    digits[--pos] = static_cast<char>('0' + value % 10);
    value /= 10;
  } while (value != 0);

  WriteOutput("Line truncated to ");
  WriteOutput(ConstRawData(&digits[pos], sizeof(digits) - pos));
  WriteOutput(" characters (MAX_LINE_SIZE).");
  LineFeed();
}

/// 清除当前行 / Clear the current line
void ClearLine() { WriteOutput(CLEAR_LINE); }

/// 清除整个终端屏幕 / Clear the entire terminal screen
void Clear() { WriteOutput(CLEAR_ALL); }

/**
 * @brief 显示历史记录中的输入行并更新终端显示 / Display history input line and update
 * terminal
 * @note `history_index_ < 0` 时回显当前输入行 / Echoes current line when `history_index_
 * < 0`
 */
void ShowHistory()
{
  ClearLine();
  ShowHeader();
  offset_ = 0;
  if (history_index_ >= 0)
  {
    const auto& line = HistoryFromNewest(history_index_);
    WriteOutput(ConstRawData(line.data(), HistoryLineSize(line)));
  }
  else
  {
    WriteOutput(ConstRawData(input_line_.data(), input_len_));
  }
}

/// 复制历史命令到输入行并重置光标与历史索引 / Copy history to input line and reset state
void CopyHistoryToInputLine()
{
  const auto& line = HistoryFromNewest(history_index_);
  input_len_ = HistoryLineSize(line);
  if (input_len_ > 0)
  {
    std::memcpy(input_line_.data(), line.data(), input_len_);
  }
  input_line_[input_len_] = '\0';
  history_index_ = -1;
  offset_ = 0;
  line_truncated_ = false;
}

/**
 * @brief 将当前输入行添加到历史记录 / Add current input line to history
 * @note 超出 `MAX_HISTORY_NUMBER` 时丢弃最旧一条 / Drops oldest when `MAX_HISTORY_NUMBER`
 * exceeded
 */
void AddHistory()
{
  HistoryLine& line = history_[history_write_index_];
  const size_t line_size = LibXR::min(input_len_, MAX_LINE_SIZE);
  input_line_[line_size] = '\0';
  if (line_size > 0)
  {
    std::memcpy(line.data(), input_line_.data(), line_size);
  }
  line[line_size] = '\0';

  history_write_index_ = (history_write_index_ + 1) % MAX_HISTORY_NUMBER;
  if (history_count_ < MAX_HISTORY_NUMBER)
  {
    history_count_++;
  }
}
