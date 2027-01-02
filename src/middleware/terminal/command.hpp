/// `Terminal` 的命令解析片段 / Command-parsing fragment of `Terminal`

/**
 * @brief 将输入行拆分为参数数组 / Split input line into argument array
 * @note 原地覆写空格为 `\0` 并写入 `arg_tab_`；超过 `MAX_ARG_NUMBER`（含命令名）时清零并
 *       拒绝整条命令。Overwrites spaces with `\0` into `arg_tab_`; clears count and
 *       rejects the command when arguments exceed `MAX_ARG_NUMBER`.
 */
void GetArgs()
{
  arg_number_ = 0;
  for (int i = 0; input_line_[i] != '\0'; i++)
  {
    if (input_line_[i] == ' ')
    {
      input_line_[i] = '\0';
    }
    else if (i == 0 || input_line_[i - 1] == '\0')
    {
      if (arg_number_ >= MAX_ARG_NUMBER)
      {
        arg_number_ = 0;
        WriteOutput("Too many arguments.");
        LineFeed();
        return;
      }
      arg_tab_[arg_number_++] = &input_line_[i];
    }
  }
}

/**
 * @brief 将路径字符串解析为目录对象 / Resolve path string to directory object
 * @param path 目录路径（需可写缓冲区） / Directory path (writable buffer required)
 * @return 目录指针，找不到返回 `nullptr` / Directory pointer, or `nullptr` if not found
 */
RamFS::Dir* Path2Dir(char* path)
{
  if (path == nullptr)
  {
    return nullptr;
  }

  size_t index = 0;
  RamFS::Dir* dir = current_dir_;

  if (*path == '/')
  {
    index++;
    dir = &ramfs_.root_;
    if (path[index] == '\0')
    {
      return dir;
    }
  }

  for (size_t i = 0; i < MAX_LINE_SIZE; i++)
  {
    auto tmp = strchr(path + index, '/');
    if (tmp == nullptr)
    {
      return dir->FindDir(path + index);
    }
    else if (tmp == path + index)
    {
      return nullptr;
    }
    else
    {
      tmp[0] = '\0';
      dir = dir->FindDir(path + index);
      tmp[0] = '/';
      index = static_cast<size_t>(tmp - path + 1);
      if (path[index] == '\0' || dir == nullptr)
      {
        return dir;
      }
    }
  }

  return nullptr;
}

/**
 * @brief 将路径字符串解析为文件对象 / Resolve path string to file object
 * @param path 文件路径（需可写缓冲区） / File path (writable buffer required)
 * @return 文件指针，找不到返回 `nullptr` / File pointer, or `nullptr` if not found
 */
RamFS::File* Path2File(char* path)
{
  if (path == nullptr)
  {
    return nullptr;
  }

  auto name = StrchrRev(path, '/');

  if (name == nullptr)
  {
    return current_dir_->FindFile(path);
  }

  if (name[1] == '\0')
  {
    return nullptr;
  }

  *name = '\0';
  RamFS::Dir* dir = name == path ? &ramfs_.root_ : Path2Dir(path);
  *name = '/';
  if (dir != nullptr)
  {
    return dir->FindFile(name + 1);
  }
  else
  {
    return nullptr;
  }
}

/**
 * @brief 解析并执行输入命令 / Parse and execute entered command
 * @pre 调用方须持有 `write_mutex_` / Caller must hold `write_mutex_`.
 * @note 仅内建 `cd`/`ls`，其余按 RamFS 文件执行 / Only `cd`/`ls` built-in; others run
 *       RamFS file.
 */
void ExecuteCommand()
{
  AddHistory();

  GetArgs();

  if (arg_number_ == 0)
  {
    return;
  }

  if (strcmp(arg_tab_[0], "cd") == 0)
  {
    RamFS::Dir* dir = arg_number_ >= 2 ? Path2Dir(arg_tab_[1]) : nullptr;
    if (dir != nullptr)
    {
      current_dir_ = dir;
    }
    LineFeed();
    return;
  }

  if (strcmp(arg_tab_[0], "ls") == 0)
  {
    auto ls_fun = [&](RamFS::FsNode& item)
    {
      switch (item.GetNodeType())
      {
        case RamFS::FsNodeType::DIR:
          WriteOutput("d ");
          break;
        case RamFS::FsNodeType::FILE:
          if (static_cast<RamFS::File&>(item).IsExecutable())
          {
            WriteOutput("x ");
          }
          else
          {
            WriteOutput("f ");
          }
          break;
        case RamFS::FsNodeType::CUSTOM:
          WriteOutput("? ");
          break;
        default:
          WriteOutput("? ");
          break;
      }
      WriteOutput(item.GetName());
      this->LineFeed();
      return ErrorCode::OK;
    };

    current_dir_->Foreach(ls_fun);
    return;
  }

  auto* ans = Path2File(arg_tab_[0]);

  if (ans == nullptr)
  {
    WriteOutput("Command not found.");
    LineFeed();
    return;
  }

  if (!ans->IsExecutable())
  {
    WriteOutput("Not an executable file.");
    LineFeed();
    return;
  }

  // 输出尽力提交后执行命令 / Commit output on a best-effort basis before running it.
  (void)write_stream_.Commit();
  write_mutex_->Unlock();
  ans->Run(arg_number_, arg_tab_);
  write_mutex_->Lock();
}

/**
 * @brief 命令自动补全 / Auto-complete command
 * @note 仅补全位于尾部的第一参数 / Completes only the first argument at cursor tail
 */
void AutoComplete()
{
  /* skip space */
  char* path = &input_line_[0];
  while (*path == ' ')
  {
    path++;
  }

  /* find last '/' in first argument */
  char *tmp = path, *path_end = path;

  while (*tmp != ' ' && *tmp != '\0')
  {
    if (*tmp == '/')
    {
      path_end = tmp;
    }
    tmp++;
  }

  /* return if not need complete */
  if (tmp - &input_line_[0] != static_cast<int>(input_len_) + offset_)
  {
    return;
  }

  /* get start of prefix */
  char* prefix_start = nullptr;
  RamFS::Dir* dir = nullptr;

  if (path_end == path)
  {
    dir = current_dir_;
    prefix_start = path_end;
  }
  else
  {
    prefix_start = path_end + 1;
  }

  /* find dir*/
  if (dir == nullptr)
  {
    *path_end = '\0';
    dir = Path2Dir(path);
    *path_end = '/';
    if (dir == nullptr)
    {
      return;
    }
  }

  /* prepare for single-pass match */
  if (*prefix_start == '/')
  {
    prefix_start++;
  }

  const size_t prefix_len = static_cast<size_t>(tmp - prefix_start);
  RamFS::FsNode* first_match = nullptr;
  uint32_t match_count = 0;
  size_t shared_prefix_len = 0;

  dir->Foreach(
      [&](RamFS::FsNode& node)
      {
        const char* const name = node.GetName();
        if (strncmp(name, prefix_start, prefix_len) != 0)
        {
          return ErrorCode::OK;
        }

        const size_t name_len = strlen(name);
        ++match_count;
        if (match_count == 1U)
        {
          first_match = &node;
          shared_prefix_len = name_len;
          return ErrorCode::OK;
        }

        if (match_count == 2U)
        {
          this->LineFeed();
          const char* const first_name = first_match->GetName();
          WriteOutput(ConstRawData(first_name, shared_prefix_len));
          this->LineFeed();
        }

        WriteOutput(ConstRawData(name, name_len));
        this->LineFeed();

        const char* const ref_name = first_match->GetName();
        const size_t limit = shared_prefix_len < name_len ? shared_prefix_len : name_len;
        size_t lcp = prefix_len;
        while (lcp < limit && name[lcp] == ref_name[lcp])
        {
          ++lcp;
        }
        shared_prefix_len = lcp;

        return ErrorCode::OK;
      });

  if (match_count == 0U)
  {
    return;
  }

  if (match_count == 1U)
  {
    const char* const first_name = first_match->GetName();
    for (size_t i = prefix_len; i < shared_prefix_len; ++i)
    {
      DisplayChar(first_name[i]);
    }
    return;
  }

  ShowHeader();
  WriteOutput(ConstRawData(input_line_.data(), input_len_));

  const char* const ref_name = first_match->GetName();
  for (size_t i = prefix_len; i < shared_prefix_len; ++i)
  {
    DisplayChar(ref_name[i]);
  }
}
