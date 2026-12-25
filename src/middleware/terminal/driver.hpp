/**
 * @file
 * @brief 终端线程与轮询入口 / Thread and polling entry points for Terminal.
 */

/**
 * @brief 在线程中读取输入并驱动终端 / Read input and drive the terminal in a thread.
 * @param term 终端实例 / Terminal instance.
 * @note 无数据时通过零长度同步读等待队列非空；取得输入后，在 write_mutex_ 保护下
 *       解析并提交输出。
 *       With no data, a zero-length synchronous read waits for a nonempty queue.
 *       Received input is parsed and output committed under write_mutex_.
 */
static void ThreadFun(Terminal* term)
{
  auto sync_read = MakeSync(*term->read_port_);

  while (true)
  {
    term->request_read_size_ = LibXR::min(term->read_port_->Size(), READ_BUFF_SIZE);
    auto buffer = RawData(term->read_buff_, term->request_read_size_);

    if (sync_read(buffer) == ErrorCode::OK && term->request_read_size_ > 0)
    {
      term->write_mutex_->Lock();
      term->Parse(buffer);
      (void)term->write_stream_.Commit();
      term->write_mutex_->Unlock();
    }
  }
}

/**
 * @brief 检查读取结果并推进终端输入 / Check read completion and advance terminal input.
 * @param term 终端实例 / Terminal instance.
 * @note 首次调用发起读取；若同步完成为 DONE 则立即解析。RUNNING 时返回，DONE 时解析并
 *       提交输出，再发起下次读取。ERROR 时重新读取。解析和输出提交受 write_mutex_ 保护。
 *       Starts a read on first use and parses inline DONE results immediately. Returns
 *       for RUNNING. On DONE, parses and commits output, then starts the next read. On
 *       ERROR, restarts reading. Parsing and output submission hold write_mutex_.
 */
static void TaskFun(Terminal* term)
{
  auto start_read = [&]()
  {
    term->request_read_size_ =
        LibXR::min(LibXR::max(1u, term->read_port_->Size()), READ_BUFF_SIZE);
    auto buffer = RawData(term->read_buff_, term->request_read_size_);
    term->read_state_.store(ReadState::RUNNING, std::memory_order_release);
    term->read_req_ = (*term->read_port_)(buffer, term->read_cb_);
    if (!term->read_req_.Ok())
    {
      term->read_state_.store(ReadState::ERROR, std::memory_order_release);
    }
  };

  while (true)
  {
    const auto status = term->read_state_.load(std::memory_order_acquire);
    switch (status)
    {
      case ReadState::READY:
      {
        start_read();
        if (term->read_state_.load(std::memory_order_acquire) == ReadState::DONE)
        {
          continue;
        }
        return;
      }
      case ReadState::RUNNING:
        return;
      case ReadState::DONE:
      {
        term->write_mutex_->Lock();
        auto buffer = RawData(term->read_buff_, term->request_read_size_);
        term->Parse(buffer);
        (void)term->write_stream_.Commit();
        term->write_mutex_->Unlock();
        start_read();
        return;
      }
      case ReadState::ERROR:
      {
        start_read();
        return;
      }
    }
  }
}
